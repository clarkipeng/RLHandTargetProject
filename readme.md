# Reinforcement Learning with Hand, Arm, Ball, and Target

![91tq56](https://github.com/user-attachments/assets/6d6aa8f1-bb2f-4b43-8bf5-729e08e61165)
![91tqee](https://github.com/user-attachments/assets/5594256f-c453-4f52-ba7a-844ef9eeaa43)
![91tr34](https://github.com/user-attachments/assets/8a27663a-56ef-4813-935b-09270f40613b)

## Youtube video

[https://youtu.be/dqIwWVMw7HM](https://www.youtube.com/watch?v=_yNpbxOqKTU)

## Installation / Running

In order to run this scene, load it in the Unity editor (2022.3.62f3).

Most of the relevant settings for demo-ing are under "Inference Settings" on the `Singletons > ConfigManager` object. And the Agent Neural Network can be changed by altering the model weights under "ML_Agent" or "ML_Agent_AddTouchData" on the `MLAgentTemplates` scene object.

Once the scene is playing, you can use the keyboard to move around the environment, use WASD for 2d movement, Space and Ctrl for up/down movement, and Q for locking and unlocking the camera on the projectile.

## Overview 
I adapted Ali Bharwan's [Drecon Unity implementation]([https://github.com/orangeduck/Motion-Matching](https://github.com/AliBharwani/Drecon)) [[1]](#citation1) for this project.
 
Most of the logic lives in `MLAgent.cs`

The script execution order is set in the Player Settings. The anatomy of a frame:

(1) `MLAgent.cs` updates observation state variables that are dependent on the kinematic character. It either requests an action or applies the actions from the last network output. 

(2) `AcademyManager.cs` runs one step. If `MLAgent.cs` requested a decision, it will execute the `CollectObservations()` and `OnActionReceived()`  functions of `MLAgent.cs`

(3) `PhysicsManager.cs` steps the simulation by the fixed timestep. This has to run after the PD motor targets are updated by the network in (1) or (2) 

(4) `MLAgentDirector.cs` executes. This calls the `LateFixedUpdate()` method on `MLAgent.cs`, which calculates the rewards and updates data dependent on the simulated model (center of mass, etc) that changed after the physics step. 

### ConfigManager
The ConfigManager object controls all of the relevant settings. It also has utility functions for writing and loading to JSON. Depending on the combination of settings, the number of inputs or outputs to the network can change, and `MLAgentDirector` will instantiate the proper `MLAgent` when the scene is started. 

## Training

Training runs headless on the Windows PC, with `mlagents-learn` driving batchmode players; [docs/TRAINING.md](docs/TRAINING.md) has the setup, the curriculum and the measured hit rate.

<a id="citation1"></a>[1] https://github.com/AliBharwani/Drecon
