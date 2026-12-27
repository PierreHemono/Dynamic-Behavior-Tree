# RESTORE – Stochastic Recovery

Supplementary implementation material for the article:

**Automatic Synthesis of Behavior Trees with Adaptive Failure Recovery for Robotic Disassembly**

This branch illustrates the integration of stochastic recovery mechanisms into Behavior Trees automatically generated from symbolic plans.

The implementation focuses on friction-induced blockage during robotic bus bar extraction.

## 1. PDDL execution modes

Two execution modes are introduced to distinguish nominal operations from operations requiring stochastic recovery.

| Execution mode | Generated behavior |
|---|---|
| `nominal` | Standard operation execution |
| `stochastic_recovery` | Recovery-enabled operation with stochastic decision points |

Both modes preserve the original operation identifiers, precedence constraints and planning objective.

### Nominal plan

```text
0.000: (camera_j0_0_m0_t7 m0 camera_j0_0_m0_t7) [5.000]
5.001: (pick_little_j0_9 m0 nominal) [3.000]
8.002: (place_little_j0_9 m0) [3.000]
```

### Recovery plan

```text
0.000: (pick_little_j0_9 m0 stochastic_recovery) [5.000]
5.001: (place_little_j0_9 m0) [3.000]
```

The recovery strategy is selected at execution time, allowing the symbolic planner to remain independent of the available recovery behaviors.

## 2. Automatic Behavior Tree generation

The P3 assembler converts POPF temporal plans into BehaviorTree.CPP v4 XML files.

### Requirements

- Python 3.8+
- POPF temporal planner for plan generation

### Usage

```bash
python3 P3_Assembleur.py plan.txt
```

The maximum number of recovery attempts can be configured using:

```bash
python3 P3_Assembleur.py plan.txt --max-attempts 2
```

For the recovery example, the generated Behavior Tree integrates:

- Robot connection and tool initialization.
- Camera acquisition and object detection.
- Nominal extraction within a Fallback node.
- Two stochastic QueryAction nodes.
- Checkpoint-based execution restart.
- Knowledge base updates through UpdateKBDecorator.
- Tool-dependent placement operations.

## 3. Recovery behaviors

The experimental implementation considers three recovery behaviors.

| ID | Recovery strategy | Description |
|---|---|---|
| F1 | Search-space | Alternative grasp positions using the soft gripper. |
| F2 | Alternative | Tool exchange and extraction using the rigid gripper. |
| B1 | Rollback | Return to a predefined checkpoint, renewed perception and nominal extraction retry. |

## 4. Stochastic recovery selection

Recovery behaviors are selected dynamically through QueryAction nodes using a Q-table and a softmax selection policy.

Each QueryAction represents a recovery decision point. The selected behavior depends on the current recovery state and the admissible candidates.

Example of a generated query:

```xml
<QueryAction
    name="Bus_Bar_Recovery_R1"
    selector="QTable"
    restart_checkpoint="Restart_Checkpoint"
    remaining_restarts="{@s2_restarts_remaining}"
    context='json({"domains":["Pick"],"operation":"Pick_Bus_Bar","code":"Pick_Little_failed m0","recovery_step":1})'/>
```

The second decision point is activated when extraction remains unsuccessful and another recovery attempt is permitted.

### Learning parameters

| Parameter | Value |
|---|---:|
| Learning rate (α) | 0.1 |
| Discount factor (γ) | 0.95 |
| Softmax temperature (τ) | 0.5 |
| Success reward | +1 |
| Failure reward | −1 |
| Maximum recovery attempts | 2 |

## 5. Implementation scope

This branch provides supplementary implementation details for the stochastic recovery scenario investigated in the article.

Behavior Tree generation can be performed independently of the robotic platform. Physical execution requires the corresponding BehaviorTree.CPP runtime, custom action nodes, recovery policies and robot interfaces.