using System;
using Unity.MLAgents;
using Unity.MLAgents.Actuators;
using Unity.MLAgents.Demonstrations;
using Unity.MLAgents.Policies;
using UnityEngine;

namespace Training
{
    /// <summary>
    /// Builds N independent arenas at startup (command line: -arenas N, default 8), each an arm, a pedestal, a ball and a target,
    /// far enough apart that nothing crosses over. Sizes the behavior from the arm itself, so the scene needs no hand-kept numbers.
    /// </summary>
    [DefaultExecutionOrder(100)] // after ConfigManager.Awake
    public class ArenaSpawner : MonoBehaviour
    {
        public GameObject armPrefab, ballPrefab, targetPrefab;
        public int arenas = 8;
        public float spacing = 400f;
        public const string Behavior = "Throw";

        void Awake()
        {
            Application.targetFrameRate = -1;
            Time.maximumDeltaTime = 1f / 3f;
            int n = ArgInt("-arenas", arenas);
            string demoDir = ArgString("-demoDir");   // ml/demo.py: record every arena's episodes as an ML-Agents .demo file in this directory
            int actions = ThrowAgent.CountActions(armPrefab);
            int obs = ThrowAgent.CountObservations(actions);
            Physics.defaultSolverIterations = ConfigManager.Instance.solverIterations;
            Physics.defaultSolverVelocityIterations = ConfigManager.Instance.solverIterations;
            int layer = LayerMask.NameToLayer("test_model");
            Debug.Log($"[train] {n} arenas, {obs} observations, {actions} actions, physics {1f / Time.fixedDeltaTime:0} Hz");
            for (int i = 0; i < n; i++)
            {
                var go = new GameObject($"Arena {i}");
                go.SetActive(false);
                var bp = go.AddComponent<BehaviorParameters>();
                bp.BehaviorName = Behavior;
                bp.BrainParameters.VectorObservationSize = obs;
                bp.BrainParameters.NumStackedVectorObservations = 1;
                bp.BrainParameters.ActionSpec = ActionSpec.MakeContinuous(actions);
                var agent = go.AddComponent<ThrowAgent>();
                agent.armPrefab = armPrefab;
                agent.ballPrefab = ballPrefab;
                agent.targetPrefab = targetPrefab;
                agent.armLayer = layer;
                agent.arenaIndex = i;
                agent.arenaCount = n;
                agent.spacing = spacing;   // the agent places its arena when it builds the scene (world_scale is known only then)
                if (demoDir != null)
                {
                    var rec = go.AddComponent<DemonstrationRecorder>();
                    rec.Record = true; rec.DemonstrationName = $"swing{i}"; rec.DemonstrationDirectory = demoDir;
                }
                var dr = go.AddComponent<DecisionRequester>();
                dr.DecisionPeriod = ThrowAgent.PhysicsStepsPerDecision;
                dr.TakeActionsBetweenDecisions = true;
                go.SetActive(true);
            }
        }

        static string ArgString(string name)
        {
            var args = Environment.GetCommandLineArgs();
            int i = Array.IndexOf(args, name);
            return i >= 0 && i + 1 < args.Length ? args[i + 1] : null;
        }

        static int ArgInt(string name, int fallback)
        {
            var args = Environment.GetCommandLineArgs();
            int i = Array.IndexOf(args, name);
            return i >= 0 && i + 1 < args.Length && int.TryParse(args[i + 1], out int v) ? v : fallback;
        }
    }
}
