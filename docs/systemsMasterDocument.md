# "OhPossum" Systems Engineering 
# Master Document 
## Executive Summary 
This document consolidates all systems engineering work pertaining to project "OhPossum", a pan-tilt turret.
The engineering is staged: single axis (pan-only) prototype is to be built and tested first to de-risk interfaces and build team experience and knowledge - this will be termed stage 1 (STG-1). 
The second axis (tilt) will then take the learnings from the first stage, and apply them in order to complete the dual axis turret - this will be termed stage 2 (STG-2). 
Finally, deterrent functionality will be added to the system - this will be termed stage 3 (STG-3). 

## System Boundaries
"The System" = Anything that is required to perform functionality described in stage 3

"The Turret" = A system underneath "The System" - the pan and tilt axis implementation 

"The Deterrent" = A system underneath "The System" - includes the physical items required in The Deterrent implementation


## Acronyms
| Acronym | Text |
| --- | --- |
|ASS|Assumption|
|BOM|Bill Of Materials|
|COTS|Commercial Off The Shelf|
|CT|Constraint|
|DE|Dependencies|
|FR|Functional Requirement|
|HMI|Human Machine Interface|
| ICD | Interface Control Document |
| ID | Identification |
|ItR|Interface Requirement|
|PrR|Performance Requirement|
|PSU | Power Supply Unit|
|RL|Reliability Requirement|
| SDD | System Design Document |
|SR|Safety Requirement|
|STG|Stage (in development)|
| SyRS | System Requirement Specification |
| UC | Use Case |
| UI | User Interface |
## Concept of Operations (ConOps)
### Use Cases
|Use Case ID| Use Case | Summary | 
| --- | ---| --- |
| UC-1 | Single axis bench test | Prove the mechanical, electrical and software interfaces|
| UC-2 | Pan/tilt axis bench test | Prove mechanical, electrical and software interfaces for both axis prior to full implementation|
| UC-3| Manual operation | Operator uses manual inputs to control pan/tilt axis from a User Interface (UI)|
| UC-4 | Deterrent | Automatically track and identify, using a water stream to deter the target|
### Operating Environments
|Environment| Conditions | Notes | 
| --- | ---| --- |
|Bench test/development| 5-40 degrees celsius, located on a desk, powered by a bench PSU | For single and dual axis bench test (UC-1 & UC-2)|
|Outside - under cover | 5-40 degrees celsius, outdoor humidity, no rain on electronics |  
### Operational Modes
|Mode|Description|Entry/Exit|
|---|---|---|
|OFF|Unpowered|Power turned off/power turned on|
|STANDBY|Powered, homing functions have been performed, deterrent system disabled| Enters mode directly after power on / exits upon selection of any other state |
|MANUAL|Operator drives pan/tilt and enables/disables deterrent | User selects manual mode / exits upon selection of any other state|
|AUTO-TRACK|Detects and follows a target, deterrent disabled | User selects AUTO-TRACK mode / exits upon selection of another state|
|AUTO-TRACK DETERRENT ENABLED|Detects and follows a target, when a valid target is locked, deterrent is enabled|User selects AUTO-TRACK DETERRENT ENABLED mode / exits upon selection of any other state|
|EMERGENCY STOP|Emergency stop breaks motor & deterrent circuits, stopping motor motion and disabling deterrent |User enables emergency stop/user disables emergency stop and begins TBD restart process|
### Support & Maintenance Needs
- Consumables:
    - Refill water reservoir 
    - Battery charging (TBD - not included in UC-1 or UC-2 but may be introduced in UC-3/4)
- Diagnostics:
    - Session log - TBD
    - Status lights - TBD
- Wear items:
    - 3D printed items can be easily printed, or upgraded to machined metal parts at a later date
    - Motors - the loads and speeds are well within safe limits - therefore wear should be slowed
- Design modularity:
    - Ability to switch deterrent - TBD
    - Ability to add another axis. Or ability to move in translation - TBD
## System Requirements Specification (SyRS) 
# TODO: confirm all TBDs & complete TODOs
**Note**
- T = Test - record quantitative data to very performance against pass/fail criteria
- D = Demonstration - operate described system in specified environment to visually observe functionality/behaviour 
- I = Inspection - examine hardware, software or documentation to confirm compliance, doesn't require operation of the system
- A = Analysis - uses mathematical models, simulations, calculations to predict behaviour and verify requirements 

### Functional Requirements
What The System must do.
|ID|Requirement|Verification Method|Stage|
|---|---|---|---|
|FR-01|The Turret shall detect a target of size >0.1m^2 but <0.6m^2 within range specified in PrR-08|T|STG-2|
|FR-02| The Turret camera shall acquire a video stream of a forward field of view large enough to satisfy FR-01|D|STG-2|
|FR-03|The Turret shall rotate the pan axis to a commanded angle within +/- 2 degrees of accuracy|T|STG-1|
|FR-04|The Turret shall rotate the tilt axis to a commanded angle within +/- 2 degrees of accuracy|T|STG-2|
|FR-05|The HMI shall provide manual positional control of pan axis position|D|STG-1|
|FR-06|The HMI shall provide manual positional control of tilt axis position|D|STG-2|
|FR-07|The System shall enter the EMERGENCY-STOP state within 200ms of the E-STOP being triggered by a user|T|All|
|FR-08|When in the AUTO-TRACK DETERRENT ENABLED mode The System shall activate The Deterrent only when a valid target is acquired with target certainty >=80% and commanded angle within +/- 2 degrees of accuracy|T|STG-2|
|FR-09|The HMI shall provide manual control of The Deterrent, specifically the ability to disable or enable The Deterrent|D|STG-2|
|FR-10|When in the AUTO-TRACK or AUTO-TRACK DETERRENT ENABLED mode The Turret shall automatically rotate the pan and tilt axis to self-calculated angles|D|STG-2|

### Non-Functional Requirements
Performance, reliability, safety. 
|ID|Requirement|Verification Method|Stage|
|---|---|---|---|
|PrR-01|The Turret tracking loop shall update at >=30 Hz|T|STG-2&3|
|PrR-02|The Turret shall be able track a target moving >=0.833 m/s in the pan axis|T|STG-1|
|PrR-03|The Turret shall be able track a target moving >=0.833 m/s in the tilt axis|T|STG-2|
|PrR-04|The Turret shall rotate about the pan axis at a speed of 1.67 rad/s|T|STG-1|
|PrR-05|The Turret shall rotate about the tilt axis at a speed of 1.67 rad/s|T|STG-2|
|PrR-06|The Turret shall have a pan axis range of >=180 degrees|T|STG-1|
|PrR-07|The Turret shall have a tilt axis range of >=90 degrees|T|STG-2|
|PrR-08|The System shall have an effective operating range >=1m and <=5m|T|STG-3|
|PrR-09|The System shall have an aim error <=+/-3 degrees when actively tracking a valid target moving at the speeds specified in PrR-02 & PrR-03|T|STG-3|

|ID|Requirement|Verification Method|Stage|
|---|---|---|---|
|RL-01|The System shall operate continuously for >=10 minutes without any loss of functionality|D|All|
|RL-02|The System shall keep all electrical components described in TBD BOM within duty and thermal limits during continuous operation duration described in RL-01|T|All|
|RL-03|On target loss >2 seconds, The Turret shall return to a pre-defined home/search state (TBD) without oscillation|D|STG-2&3|
|RL-04|During a power interruption, The System shall transition current mode to STANDBY mode without manual reconfiguration|D|All|

|ID|Requirement|Verification Method|Stage|
|---|---|---|---|
|SR-01|The E-STOP is a hardware cutoff of actuators and deterrent, independent of software|D|All|
|SR-02|When a water deterrent is equipped, electronics described in TBD BOM shall be rated to >=IP54 or housed in enclosures rated to >=IP54|I|STG-3|
|SR-03|The System shall power up in STANDBY with The Deterrent disabled (fail-safe default)|D|All|
|SR-04|The System shall have no pinch points accessible that permit objects >=12mm|I|All|

### Interface Requirements
External systems, users, hardware 
|ID|Requirement|Verification Method|Stage|
|---|---|---|---|
|ItR-01|All actuators shall accept TBD Hz PWM signals|I|All|
|ItR-02|The Deterrent must attach to Stage 1&2 implementation|D|STG-3|
|ItR-03|The operator UI must connect over TBD protocol (USB, Ethernet)|D|STG-1|

### Constraints
Regulatory, environmental 
|ID|Constraint|Enforced By|Stage|
|---|---|---|---|
|CT-01|Power implementation shall be compatible with water based deterrent|SR-02|STG-3|
|CT-02|Electrical noise must not cause compute resets or dropouts|CT-02|All|
|CT-03|Operating temperature >=5 degrees celsius and <=40 degrees celsius|CT-03|All|
|CT-04|Electronics in TBD BOM shall be rated to >=IP54|SR-02|STG-3|
|CT-05|Where custom parts are necessary The System must be largely buildable on the Bambu Labs X1C 3D printer (256mm^3), printing in segments is possible|CT-05|All|
|CT-06|The System shall use off the shelf parts where possible - noting custom PCB or manufacturing outside of methods described in CT-05 may be possible|CT-06|All|


### Assumptions & Dependencies
|ID|Assumption|Stage|
|---|---|---|
|ASS-01|Ambient lighting is adeqaute for camera detection|STG-2|
|ASS-02|A single target of interest is present at a time|STG-2&3|
|ASS-03|An operator is present to arm and E-STOP when deterrent is enabled|STG-3|
|ASS-04|The System is placed on a level, stable surface|All|

|ID|Dependency|Stage|
|---|---|---|
|DE-01|Selected COTS parts are obtainable|All|
|DE-02|A reliable power supply is available for The System|All|

## System Architecture
### State Diagram
```mermaid
stateDiagram
  [*] --> OFF
  OFF --> STANDBY: Power on (auto boot)
  STANDBY --> MANUAL: user select manual mode
  STANDBY --> AUTO_TRACK: user select auto mode
  STANDBY --> AUTO_TRACK_DETERRENT_ENABLED: user select auto deterrent enabled mode
   AUTO_TRACK_DETERRENT_ENABLED
  ANY_MODE-->STANDBY
  ANY_MODE -->  EMERGENCY_STOP: user enable mechanical E_STOP
  OFF --> [*]
```
### Functional Decomposition
What functions The System performs.
```mermaid
flowchart TD
  F1[F1: Sense<br/>capture frame] -->|video frame| F2[F2: Detect/Track<br/>target position]
  F2 -->|target position| F3[F3: Aim<br/>drive pan + tilt]
  F3 -->|on-target| F5[F5: Engage<br/>activate deterrent]
  F4[F4: Decide<br/> if deterrent armed]
  F4 -->|fire enable| F5
  F7[F7: Control/UI<br/>commands, E-STOP] -->|mode select/ E-STOP| F3
  F7 --> |deterrent enabled mode| F4
  F7 -->|operator input| F2
  F6[F6: Power] -.->F1
  F6 -.-> F4
  F6 -.-> F2
  F6 -.-> F3
  F6 -.-> F5
  F6 -.-> F7
```

### System Breakdown
#### Mechanical/electrical/software

### Physical Block Diagram

## Interface Control Document (ICD)
### Mechanical Interfaces
Mounts etc.

### Electrical Interfaces (TODO: SASHA)
Power rails, signal lines.

### Data/Comms Interfaces 

![Data ICD - Auto-Tracking Turret](dataICDv1.png)

### Human/Machine Interfaces (TODO: SASHA)
Controls/e-stop etc. 

## System Design Document (SDD)
### Stage 1: Pan-Axis Design
#### Electrical
| Design Decision | Rationale |
|---|---|
| Axis Rotation Motors: DC motors | We already had high quality, high torque motors, DC motors allow for a more compact design |
| Axis Encoders: AS5600 | Cheap, common in similar projects, widely supported, simple, and achieve a resolution of ~0.09 degrees (sufficient for at least baseline testing) |
| Axis Limit Switches | Already had these components. They perform the same function as other alternatives (e.g. hall effect sensors) but are extremely simple. |
| Control Board: Raspberry Pi Pico | Already had this component. Relatively cheap and performant microcontroller, more than capable for this project. |
| Use of sliprings | Already had access to high quality sliprings. Allows for full 360 degrees range of motion if desired. |

#### Software
| Design Decision | Rationale |
|---|---|
| Implementation Language: C (and C++ optionally) | Performant, low level flexibility, support via Pico SDK, and developer familiarity |
| Comms Interface: USB | Fast data rates, supported by the Pico SDK, and simplifies comms/reprogramming into a single interface without the need for a Raspberry Pi Debug Probe |
| Comms Data Serialisation: Protobuf | More structured (compared to initial plain ASCII message version), reduces code duplication |
| Comms Data Framing: COBS | Allows for comms re-sync with low overhead (compared to HDLC, SLIP, etc) |
| Execution Architecture: RTOS | Able to achieve the same 1000 Hz control loop timing as the initial bare metal implementation. Scales better when introducing new tasks (e.g. health/fault monitoring). Personal project learning experience. |

#### Mechanical
| Design Decision | Rationale |
|---|---|
|Changed axle shaft/bottom plate interface design from threaded to sliding with fasteners|The sliding implementation improves assembly dramatically, it is also much easier to finely tune tolerances|
|Removal of limit switch stand-offs|Once the distances between the top plate and bottom plate were correct, the stand-offs were no longer necessary, allowing for a more simple, elegant design|
|1st stage pan-axis design is open to the environment|Due to water-based deterrents not being introduced till stage 3, it was not worth complicating the initial design and slowing progress to design for something not currently within scope. Especially because it is expected that it will be easy to retrofit|
|Sinking bearing interface below top of top plate|There was a desire to reduce the overall height of the stage 1 design, this will minimise the total design footprint. Also, will likely make integration between stage 1 and 2 easier|

### Stage 2: Dual-Axis Design
#### Electrical
| Design Decision | Rationale |
|---|---|
| Video Processor Board: Raspberry Pi 5 + AI HAT+ | Already had the RPi5, with sufficient compute for non-accelerated project functionality. AI HAT+ selected as we wanted to run the object detection/tracking onboard the system. Seemed to be the most suitable component at the time for achieving 30+ FPS and simplest to integrate with the RPi5. |
| Camera: Raspberry Pi Camera Module 3 | Compatible with the RPi5, and able to capture frames at 30+ FPS |


#### Software (TODO)
|Design Decision|Rationale|
|---|---|

#### Mechanical (TODO)
|Design Decision|Rationale|
|---|---|

### Stage 3: Dual-Axis with Deterrent Design 
#### Electrical
|Design Decision|Rationale|
|---|---|


#### Software
|Design Decision|Rationale|
|---|---|

#### Mechanical 
|Design Decision|Rationale|
|---|---|

## Verification & Validation Plan
Verification runs in 3 staged efforts to match the build strategy: stage 1 verifies the pan-axis (single-axis) prototype, stage 2 verifies the dual axis prototype, stage 3 verifies the dual axis prototype with deterrent functionality. Methods are Test, Demonstration, Inspection and Analysis. 

**Note**
- T = Test - record quantitative data to very performance against pass/fail criteria
- D = Demonstration - operate described system in specified environment to visually observe functionality/behaviour 
- I = Inspection - examine hardware, software or documentation to confirm compliance, doesn't require operation of the system
- A = Analysis - uses mathematical models, simulations, calculations to predict behaviour and verify requirements 
### Test Cases & Scenarios
#### Test Environments 
|ID|Environment|Setup|
|---|---|---|
|TE-1|Bench (single axis)|Desktop, bench PSU, manually commanded position|
|TE-2|Bench (dual axis)|Desktop, bench PSU, moving or fixed target, automatic tracking|
|TE-3|Analysis/Simulation/CAD|Torque/stress and thermal checks for analysis-verified items|
|TE-4|Outdoors|Covered area, water resovoir, splash-safe layout|
#### Test Cases Affecting All Stages - Re-run at every stage
|Test|Verifies|Method|Pre-Condition/Set-up|Acceptance Criteria|Environment|Result (Pass/Fail-Date)|
|---|---|---|---|---|---|---|
|TC-ALL-01|FR-07|T|The System is in motion and deterrent is active (if applicable - STG-3)|Test The System in MANUAL, AUTO-TRACK or AUTO-TRACK DETERRENT ENABLED modes, when pre-condition is met and user triggers E-STOP, time to de-energize actuators and deterrent (if applicable - STG-3) must be <200ms|TE-1 (STG-1), TE-2 (STG-2) or TE-4 (STG-3)||
|TC-ALL-02|RL-01|D|Nil|Demonstration of The System in MANUAL, AUTO-TRACK or AUTO-TRACK DETERRENT ENABLED modes, with 1 target engagement >=20 seconds every minute for 10 minutes without any loss of function|TE-1 (STG-1), TE-2 (STG-2) or TE-4 (STG-3)||
|TC-ALL-03|RL-02|T|During RL-01 test run|Test no electrical components in The System BOM exceeds temperature ranges and/or durations listed in their individual data sheets|TE-1 (STG-1), TE-2 (STG-2) or TE-4 (STG-3)||
|TC-ALL-04|RL-04|D|The System is running in MANUAL, AUTO-TRACK or AUTO-TRACK DETERRENT ENABLED mode|Power interrrupted and restored 5 times; system returns to STANDBY mode each time with no manual reconfiguration|TE-1 (STG-1), TE-2 (STG-2) or TE-4 (STG-3)||
|TC-ALL-05|SR-01|D|A means to halt or hang the control software|With the software non-responsive, user pressing the E-STOP still removes power from the actuators and deterrent|TE-1 (STG-1), TE-2 (STG-2) or TE-4 (STG-3)||
|TC-ALL-06|SR-03|D|System powered off|Power on 5 times; The System boots to STANDBY mode with the deterrent disabled every time|TE-1 (STG-1), TE-2 (STG-2) or TE-4 (STG-3)||
|TC-ALL-07|SR-04|I|The System is fully assembled (for it's relevant engineering stage)|No accessible pinch point admits an object >=12mm at any time during operation|TE-1 (STG-1), TE-2 (STG-2) or TE-4 (STG-3)||
|TC-ALL-08|ItR-01|I|Requrie datasheets|Every actuator accepts The System's PWM frequency (TBD Hz); values recorded|TE-3||
#### Stage 1 - Pan-Axis (Single-Axis) Test Cases
|Test|Verifies|Method|Pre-Condition/Set-up|Acceptance Criteria|Environment|Result (Pass/Fail-Date)|
|---|---|---|---|---|---|---|
|TC-STG1-01|FR-03|T|Pan prototype powered; angle reference fixed to the pan axis; home position set|Command 0 degrees, +/- 45 degrees, +/- 90 degrees achieved within +/- 2 degrees at every point, repeat each position 3 times|TE-1||
|TC-STG1-02|FR-05|D|Pan prototype with HMI connected|Operator commands 5 different pan positions from the HMI and the pan axis rotates to each|TE-1||
|TC-STG1-03|PrR-04|T|Pan prototype; angle vs time logged|Commanded full speed sweep; measured angular velocity meets 1.67rad/s|TE-1||
|TC-STG1-04|PrR-06|T|Pan prototype; soft and mechanical limits set; angle reference fitted|Total travel between the lesser of the hard and stop limits is >=180 degrees|TE-1||
|TC-STG1-05|ItR-03|D|Nil|UI connects; sends commands and recieves telemetry; able to reconnect after a disconnect|TE-1||

#### Stage 2 - Dual-Axis (Pan & Tilt) Test Cases
|Test|Verifies|Pre-Condition/Set-up|Acceptance Criteria|Environment|Result (Pass/Fail-Date)|
|---|---|---|---|---|---|
|TC-STG2-01|PrR-01|T|Tracking loop running with a target present; loop timestamps logged|Median loop rate>= TBD Hz over >=60s|TE-2||
|TC-STG2-02||||||
|TC-STG2-03||||||
|TC-STG2-04||||||
|TC-STG2-05||||||
|TC-STG2-06||||||
|TC-STG2-07||||||
|TC-STG2-08||||||

#### Stage 3 - Dual-Axis, Deterrent Enabled Test Cases
|Test|Verifies|Pre-Condition/Set-up|Acceptance Criteria|Environment|Result (Pass/Fail-Date)|
|---|---|---|---|---|---|
|TC-STG3-01||||||
|TC-STG3-02||||||
|TC-STG3-03||||||
|TC-STG3-04||||||
|TC-STG3-05||||||
|TC-STG3-06||||||
|TC-STG3-07||||||
|TC-STG3-08||||||

## Risk Register
### Risks/Likelihood/Impact/Mitigation (TODO: SASHA)
|ID|Risk|Likelihood|Impact|Assessment|Mitigation|Stage|Status|
|---|---|---|---|---|---|---|---|
|RK-1|Data corruption & noise when transmitting USB through slip ring|Medium|High|Low fidelity, small scope test: Feed USB data through slip ring, check for data corruption & noise|Change implementation from USB to UART protocol|STG-1&2|Pending assessment|
|RK-2|Data corruption & noise when transmitting Ethernet through slip ring|Medium|High|Low fidelity, small scope test: Feed Ethernet data through slip ring, check for data corruption & noise|Change implementation from Ethernet to UART protocol (this would prevent video streaming functionality)|STG-1&2|Pending assessment|
|RK-3|Motor overheats/stalls from continuous tracking|Medium|Medium|Initial temperature testing under simulated operation conditions. Tune the motors, check success during TC-ALL-03. Ongoing temperature monitor built into The System.|Set maximum engagement time post findings in assessment and TC-ALL-03|All|Pending assessment|
|RK-4|Water contacts live electronics|Medium|High|Test: Ensure electronics or electrical housings are rated per SR-02|E-STOP?|STG-3|Pending task creation|
|RK-5|False target triggers unwanted fire|Medium|Low|None|Accept risk|STG-3|Pending task creation|
|RK-6|Loss of target tracking|Medium|Low|None|Accept risk|STG-2|Pending task creation|
|RK-8|Turret tips over during extreme or quick sweeps|Medium|Medium|None|Fasten the base of The System to a mounting platform during operation|All|Pending task creation|
|RK-9|3D printed gears fail|Low|High|Repeated fast movement stress-test|Investigate different print filaments or alternatively consider metal components|All|Pending task creation|
|RK-10|Software hangs but leaves system active (motors & deterrent)|Low|Medium|None|Thorough code review, and hardware "E-STOP" which will cut all power to actuators. Accept residual risk.|STG-3|Pending task creation|
|RK-11|Electrical engineering failure due to lack of discipline knowledge|Medium|High|None|Review critical aspects (e.g. power-related) with industry expert|All|Pending task creation|
|RK-12|Difficulty/inability to update firmware due to physical access|Medium|High|None|Mitigations could include: <br>- Incorporating debug probe into system design and providing access via direct (non-slipring) USB <br>- Assuming USB connection from the video processor board and the control system board and ethernet connection to the video processor board, SSH into video processor board and perform some flash sequence from there. Would require hardware/electrical design to access the BOOT/ENABLE (I think) pins on the control system board. <br>- Include a physical access port for reprogramming <br>- Ensure design can be easily disassembled|STG-2&3|Pending task creation|
|RK-13|Electrical component failure, and lack of modularity/ability to easily replace|Low|Medium|Monitor over time|Ensure The System can be easily disassembled and select replaceable components|All|Pending task creation|
|RK-14|Unreliable/inconsistent/noisy power to the Raspberry Pi 5 via slip ring|Medium|High|Low fidelity, small scope test: Feed power/ground lines through slip ring, check RPi5 able to be powered reliably|House the RPi5 in the base of the system to allow for a direct power connection (investigate feasibility of passing camera lines through sliprings and extra hardware required - e.g. ribbon breakout)|STG-2&3|Pending task creation|
