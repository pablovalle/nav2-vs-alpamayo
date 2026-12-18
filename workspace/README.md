# Context: Robotics + Edge AI Internship — "Robot Receptionist" Project

*Last updated: October 16, 2026*

[Comandos para lanzar MuJoCo e Isaac Sim](docs/launch_simulators.md)

[Simulation Fidelity (Perception & Localization Configurations)](docs/simulation_fidelity.md)

---

## 1. The framework: internship contract

### Description (summary)
The goal of the internship is to gain training in connecting advanced robotic platforms with Artificial Intelligence. The platform is the **Unitree G1 EDU** (humanoid). Various AI models (computer vision, navigation, small language models or SLMs) will be deployed on it **directly on the robot's hardware (Edge Computing)**.

The central technical challenge is synchronizing the robot's "body" (sensors and actuators) with its "brain" (the AI model). Of particular interest are the optimization techniques needed to run models on constrained hardware, and the impact of those techniques.

### Contract objectives
1. **Hardware integration:** ensure the connection between the robotic platform (usually via ROS2) and the AI libraries.
2. **Comparative model analysis:** measure the performance of different models on the robot's processor.
3. **Reliability & Safety:** evaluate the robustness of the models' responses, reduce error margins, and ensure the robot acts safely in unfamiliar environments.
4. **Energy efficiency (GreenAI):** minimize the power consumption of inference to extend the robot's autonomy, through model optimization.
5. **Real-world testing:** validate in a physical environment what was learned in simulation (avoiding obstacles, understanding commands, or following objects).

### Contract phases
- **I. Platform setup and baseline:** diagnostics of sensors (LiDAR, cameras) and the compute unit; installation of the stack (Ubuntu, ROS2, PyTorch/TensorFlow…); initial mobility tests without AI to obtain baseline measurements.
- **II. Model selection and optimization:** choose models according to the use case; apply compression (pruning, 4-bit/8-bit quantization); estimate the accuracy loss of the compressed model compared with the original.
- **III. Deployment and "in situ" inference:** integrate the optimized models into the robot; measure inference capability while it moves; decide what runs on the robot and what runs on a local server (orchestration).
- **IV. Validation and conclusions:** benchmark across robots or models; GreenAI audit (impact of inference on the battery); final report with results, future improvements and technical limitations.

### Situation with the supervisor
The supervisor gives considerable freedom in choosing the specific project. It is up to the student to submit a proposal.

---

## 2. The proposed project: "Robot Receptionist"

### Idea
A robot stationed at the university entrance that acts as a doorkeeper or receptionist:
1. An **SLM** talks with the person and asks what they need.
2. Depending on the answer:
   - it gives **directions** to a classroom, computed with a pathfinding algorithm on a map, or
   - if the person wishes, it **physically escorts them** to the classroom.
3. For questions about the university (schedules, services…), the SLM queries a **chatbot agent** with university information, running on the robot or in the cloud.

### Research question
**How do technical decisions about optimization and edge deployment affect the human-robot interaction experience?**

For example:
- Is the difference noticeable between a small, fast SLM (~1B) and a larger, more accurate but slower one (~3B)? Which do users prefer?
- How much latency will a person tolerate before losing trust in the robot?
- Is the cloud (better answers) worth it compared with the robot (faster, more private, less battery drain)?

The research combines **objective measures** (latency, power consumption, accuracy) with **subjective measures** (user questionnaires).

### Project phases (aligned with the contract)
- **Guaranteed core:**
  - voice conversation (ASR → SLM → TTS),
  - the SLM extracts the intent and the destination,
  - directions are computed on a map,
  - 2–3 SLMs with different quantizations are compared, on the robot versus a server.
- **Extension 1:** university information chatbot with RAG, local or in the cloud, as an orchestration analysis.
- **Extension 2:** physical escorting along a short route, measuring the impact on the battery.
- **User study:** people try several configurations and answer questionnaires.

### Metrics
**Technical (objective):**
- End-to-end latency (from when the person finishes speaking until the robot responds) and per-component latency.
- SLM tokens per second; CPU, GPU and RAM usage.
- Power consumption in watts and minutes of autonomy lost to AI (GreenAI).
- Accuracy in extracting intent and destination (% correct on a test set).
- Rate of hallucinations or unsafe responses (invented classrooms, dangerous commands accepted).
- Accuracy loss of the quantized model versus the original.

**Per interaction:**
- Did the person reach the correct classroom or receive the correct directions?
- Task time and number of times they had to repeat what they said.

**Subjective (standardized questionnaires):**
- **Godspeed:** perception of the robot (intelligence, likeability, safety…).
- **SUS:** usability.
- **RoSAS:** social attributes of the robot.

### User study design
- Within-subjects design: each participant tries 2–3 configurations (e.g. small local SLM / large local SLM / cloud) without knowing which is which, in counterbalanced order.
- Questionnaire after each condition.
- Target: 15–30 participants.

### Ethical and legal considerations
- A study involving people at the university will probably require **ethics committee approval** (at the EHU, the CEISH) and **informed consent**. This process can take weeks, so it should be started early and in parallel with the technical work.
- **Data protection:** voice is recorded in a public space. Argument in favor of on-robot processing: the audio never leaves the device and is not stored.

### Added-value aspects
- **Multilingualism:** the target languages are Spanish and Basque; English is best-effort only (nice to have, not required). Small SLMs tend to perform worse in Basque; comparing performance by language is an original analysis. There are Basque models such as Latxa (HiTZ, EHU), although it remains to be checked whether versions small enough for the robot exist.
- **Safety:** handling ambiguous, out-of-domain or dangerous requests.

### Main risks
| Risk | Mitigation |
|---|---|
| Scope too large | Guaranteed core first; extensions only if time allows |
| Navigating among people (especially with a humanoid) | Escorting only along a controlled stretch |
| Unreliable SLM or one that invents information | Structured output + real pathfinding + RAG |
| Input noise affecting ASR | Measure it as a variable; directional microphone if possible |
| Delay in ethics approval | Start the process at the beginning |
| Limited battery | GreenAI measurement; offload tasks to the server |

---

---

## Appendix: contract text (Basque / Spanish), translated; other robot options removed

**DESCRIPTION:**
The aim of this work placement is to train the student in the link between advanced robotic platforms and Artificial Intelligence. Using the Unitree G1 (humanoid), different AI models (computer vision, navigation, small language models or SLMs) will be deployed on the robot's own hardware (Edge Computing).
The placement addresses the technical challenge of synchronizing the robot's "body" (sensors and actuators) and "brain" (AI model), with particular focus on the optimization techniques required to run these models on constrained hardware and their impact.

**OBJECTIVES:**
1. Hardware Integration: Ensure the connection between the robotic platforms (mostly via ROS2) and AI libraries.
2. Comparative Model Analysis: Measure the performance of different AI models on the robot's processor.
3. Reliability & Safety: Evaluate the robustness of the responses given by AI models, reducing error margins and ensuring the robot operates safely and securely in unknown environments.
4. Energy Efficiency (GreenAI): Minimize the power consumption of inference processes, extending the robot's operational autonomy through model optimization.
5. Real-World Testing: Validate what was learned in simulation in a physical environment (obstacle avoidance, understanding commands, or object tracking).

**PHASES:**
I. Platform Configuration and Baseline — Hardware Setup: Diagnostics of the sensors (LiDAR, cameras) and compute unit of the robot (G1). Environment preparation: Install the required software stack (Ubuntu, ROS2, PyTorch/TensorFlow, etc.). First tests: Run basic mobility algorithms without AI to take baseline measurements.
II. AI Model Selection and Optimization — Model Selection: Select models according to the use case (e.g. human-interaction models for the Unitree G1). Compression Techniques: Apply Pruning and Quantization (4-bit/8-bit) to fit the models onto Edge hardware. Theoretical Analysis: Estimate the accuracy loss between the compressed model and the original.
III. Deployment and "In-situ" Inference — Deployment: Integrate the optimized models into the robot's system. Data collection: Measure the robot's ability to perform inference while it is moving. Orchestration: Decide which processes run inside the robot and which (if necessary) run with the help of a local server.
IV. Validation and Conclusions — Benchmark: Compare the results produced by each model. GreenAI Audit: Calculate the impact of inference processes on battery life. Final Report: Present the results of the model analysis, identifying future improvements and technical limitations.
