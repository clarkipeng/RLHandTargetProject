using System;
using System.Collections.Generic;
using System.Linq;
using Unity.MLAgents;
using UnityEngine;

namespace Showcase
{
    /// <summary>
    /// Records every physics step of a policy rollout into a <see cref="Take"/>.
    /// It needs no scene edits: start any build or play session with
    ///   -showcaseTake path/to/run.take [-showcaseSeconds 120] [-showcasePolicy name] [-showcaseSeed N]
    /// and it attaches itself, records, saves and quits.
    /// It finds actors by component, so it follows whatever the training scene spawns:
    /// the arm (SimCharController), balls (ProjectileScript) and targets (tag "target").
    /// </summary>
    [DefaultExecutionOrder(32000)] // after physics (570) and the agents' reward/teardown step (1100)
    public class TakeRecorder : MonoBehaviour
    {
        public string outputPath;
        public float seconds = 120f;

        readonly Take take = new Take();
        readonly Dictionary<int, (TakeActor actor, Transform root, Transform[] parts)> live =
            new Dictionary<int, (TakeActor, Transform, Transform[])>();
        readonly Dictionary<Agent, int> episodesSeen = new Dictionary<Agent, int>();
        readonly Dictionary<Training.ThrowAgent, int> hitsSeen = new Dictionary<Training.ThrowAgent, int>();
        int step;

        [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
        static void AttachFromCommandLine()
        {
            string path = Arg("-showcaseTake");
            if (string.IsNullOrEmpty(path)) return;
            var recorder = new GameObject("TakeRecorder").AddComponent<TakeRecorder>();
            recorder.outputPath = path;
            if (float.TryParse(Arg("-showcaseSeconds"), out float s)) recorder.seconds = s;
            recorder.take.policy = Arg("-showcasePolicy") ?? "";
            if (int.TryParse(Arg("-showcaseSeed"), out int seed)) UnityEngine.Random.InitState(seed); // same spawns for every policy
            DontDestroyOnLoad(recorder.gameObject);
            Debug.Log($"[showcase] recording {recorder.seconds}s to {path}");
        }

        static string Arg(string name)
        {
            var args = Environment.GetCommandLineArgs();
            int i = Array.IndexOf(args, name);
            return i >= 0 && i + 1 < args.Length ? args[i + 1] : null;
        }

        void Start() => take.stepSeconds = Time.fixedDeltaTime;

        void FixedUpdate()
        {
            TrackEpisodes();
            Discover();
            Sample();
            step++;
            take.stepCount = step;
            if (step * take.stepSeconds >= seconds) Finish();
        }

        void TrackEpisodes()
        {
            foreach (var agent in FindObjectsOfType<Agent>())
            {
                if (!agent.isActiveAndEnabled) continue;
                episodesSeen.TryGetValue(agent, out int seen);
                bool boundary = step == 0 || agent.CompletedEpisodes != seen;
                if (boundary) take.episodeStarts.Add(step);
                episodesSeen[agent] = agent.CompletedEpisodes;
                // A hit is the agent's own verdict (ball touching its target), and it ends the episode: the hit belongs to the
                // episode that just ended, so it lands on that episode's last step. The ball's hitTarget flag is a physics
                // contact, which also fires on a graze that the episode survives and is reset before the recorder sees a real hit.
                if (agent is Training.ThrowAgent throwAgent)
                {
                    hitsSeen.TryGetValue(throwAgent, out int hits);
                    if (throwAgent.HitCount != hits)
                    {
                        int hitStep = boundary ? step - 1 : step;
                        take.hitSteps.Add(hitStep);
                        MarkHit(throwAgent.LastHitPosition, hitStep);
                        hitsSeen[throwAgent] = throwAgent.HitCount;
                    }
                }
            }
        }

        void Discover()
        {
            foreach (var arm in FindObjectsOfType<SimCharController>()) Track(arm.transform, ActorKind.Arm);
            foreach (var ball in FindObjectsOfType<ProjectileScript>())
                if (ball.transform.parent == null || ball.transform.parent.GetComponentInParent<ProjectileScript>() == null)
                    Track(ball.transform, ActorKind.Ball); // the prefab nests a second ProjectileScript; keep the outermost
            foreach (var target in GameObject.FindGameObjectsWithTag("target")) Track(target.transform, ActorKind.Target);
            foreach (var prop in FindObjectsOfType<Training.ShowcaseProp>()) Track(prop.transform, ActorKind.Prop); // the ball's pedestal
        }

        void Track(Transform root, ActorKind kind)
        {
            int id = root.GetInstanceID();
            if (live.ContainsKey(id)) return;
            var parts = root.GetComponentsInChildren<MeshRenderer>(true).Select(r => r.transform).ToArray();
            var actor = new TakeActor
            {
                id = id,
                kind = kind,
                partPaths = parts.Select(p => RelativePath(root, p)).ToArray(),
                birthStep = step,
            };
            take.actors.Add(actor);
            live[id] = (actor, root, parts);
        }

        void Sample()
        {
            var dead = new List<int>();
            foreach (var (id, entry) in live)
            {
                if (entry.root == null || !entry.root.gameObject.activeInHierarchy)
                {
                    entry.actor.deathStep = step;
                    dead.Add(id);
                    continue;
                }
                var frame = new PartPose[entry.parts.Length];
                for (int i = 0; i < frame.Length; i++)
                {
                    var t = entry.parts[i];
                    frame[i] = new PartPose { position = t.position, rotation = t.rotation, scale = t.lossyScale };
                }
                entry.actor.frames.Add(frame);
            }
            foreach (var id in dead) live.Remove(id);
        }

        void MarkHit(Vector3 ballPosition, int hitStep)
        {
            foreach (var kind in new[] { ActorKind.Ball, ActorKind.Target })
            {
                var nearest = live.Values
                    .Where(e => e.actor.kind == kind && e.root != null)
                    .OrderBy(e => ((e.actor.AliveAt(hitStep) ? e.actor.Sample(0, hitStep).position : e.root.position) - ballPosition).sqrMagnitude)
                    .FirstOrDefault();
                var actor = nearest.actor;
                if (actor == null) continue;
                actor.hit = true;
                // The agent resets before Sample runs. Preserve the measured contact in the
                // outgoing episode, otherwise a fast ball can freeze a step short of the target.
                if (kind == ActorKind.Ball && actor.AliveAt(hitStep))
                    actor.frames[hitStep - actor.birthStep][0].position = ballPosition;
            }
        }

        static string RelativePath(Transform root, Transform t)
        {
            var names = new List<string>();
            for (; t != root; t = t.parent) names.Add(t.name);
            names.Reverse();
            return string.Join("/", names);
        }

        void Finish()
        {
            // Read now, not in Start: the agents set the world's gravity (gravity_scale) when their first episode begins, after Start.
            take.gravity = -Physics.gravity.y;
            take.Save(outputPath);
            int balls = take.actors.Count(a => a.kind == ActorKind.Ball);
            Debug.Log($"[showcase] saved {outputPath}: {take.stepCount} steps, {balls} balls, {take.hitSteps.Count} hits, {take.episodeStarts.Count} episodes");
            enabled = false;
#if UNITY_EDITOR
            UnityEditor.EditorApplication.Exit(0);
#else
            Application.Quit(0);
#endif
        }
    }
}
