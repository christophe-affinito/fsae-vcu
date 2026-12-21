# FSAE VCU: CAN Echo and APPS Implausibility Detection

Vehicle control unit (VCU) software for UNB Formula Racing (Formula SAE Electric), built in MATLAB/Simulink and run on an NXP S32K344 controller (Audesse Flex Case E).

This repo holds two of my VCU tasks from fall 2026:

1. CAN echo: the first end-to-end test of the VCU's CAN path (receive a frame, send it back on a new ID).
2. APPS implausibility detection: the accelerator pedal safety check required by the Formula SAE rules (T.4.2), built and bench tested.

Tools: MATLAB R2025a, Simulink, NXP Model-Based Design Toolbox for S32K3, PEAK PCAN-USB and PCAN-View, Siglent bench power supply, multimeter.

---

## 1. APPS implausibility detection

### The problem

The car's accelerator pedal has two separate position sensors (APPS). If they disagree, or one fails, the car could make torque the driver didn't ask for. Formula SAE rule T.4.2 requires the VCU to:

- treat a difference of more than 10 % pedal travel between the sensors, or any sensor or wiring failure, as an implausibility, and
- stop motor power if the implausibility lasts more than 100 ms.

### How it works

Every 10 ms model step:

```mermaid
flowchart LR
    A[Sensor 1 voltage] --> C1[Convert to % pedal]
    B[Sensor 2 voltage] --> C2[Convert to % pedal]
    A --> R[Range check:<br/>each channel inside its voltage window?]
    B --> R
    C1 --> M[Mismatch check:<br/>difference > 10 %?]
    C2 --> M
    R --> T[Fault timer:<br/>5 steps = 50 ms]
    M --> T
    T --> L[Latch:<br/>pedal output forced to 0]
    C1 --> O[Pedal output =<br/>lower of the two channels]
    C2 --> O
    L --> O
```

- Conversion: `Pedal % = (V - V0) x 100 / (V100 - V0)`, per channel. Channel 1 runs 0.5 V to 4.5 V, channel 2 runs 0.25 V to 2.25 V (half the slope), so the two sensors have different transfer functions, as the rules require.
- Range check: a reading outside its window (open wire, short to ground, short to supply) is a failure.
- Mismatch check: `|pedal1 - pedal2| > 10 %` is a failure.
- Fault timer: a failure has to last 5 consecutive steps (50 ms) to latch. Shorter glitches reset the timer.
- Latch: once latched, the pedal output stays at 0 until both channels are back in range, the pedal is released (at or below 5 %), and there has been no fault for 100 ms. The system starts latched at power-up.
- Output: while the sensors agree, the pedal value is the lower of the two channels, so the request is never higher than either sensor reads.

![APPS_Logic subsystem in Simulink](images/apps_logic.png)
*The APPS_Logic subsystem (V3), built from standard Simulink blocks.*

### Design decisions

| Decision | Why |
|---|---|
| Compare in % pedal travel, not volts | The rule is written in % travel, so the check uses the rule's own units. |
| 50 ms fault timer (rule limit is 100 ms) | Leaves time inside the 100 ms for the torque message and the inverter to react. |
| Latch with a release condition | The rules don't say how to clear the fault. I chose to require a released pedal and 100 ms of healthy signals, so torque can't come back while the driver is pressing the pedal. |
| Rebuilt from standard Simulink blocks | V1 was a MATLAB Function. I rebuilt it from standard blocks so it is easier to read, explain, and review. It gave the same timing on the bench. |
| No extra pull-down resistor | I measured the VCU's analog inputs at about 12 kΩ to ground, unpowered. An open wire reads about 0 V and is caught by the range check. |

### Bench testing

No real sensor was available yet, so I used the bench supply in its place. For V3, one supply channel feeds sensor input 1 directly and input 2 through a 1.0 kΩ / 1.1 kΩ divider, so both inputs move together like a real pedal. I read the results from a CAN debug frame in PCAN-View (byte 5 = pedal %, byte 6 = status bits).

Status bits: `01` channel 1 out of range, `02` channel 2 out of range, `04` mismatch, `08` implausible now, `10` latched.

| Test (V3) | Input | Result | Pass |
|---|---|---|---|
| Pedal ramp | 0.50, 1.50, 2.50, 3.50, 4.50 V | Pedal 0, 24, 50, 75, 100 %; no fault bits | ✅ (24 % is within bench ADC uncertainty of about ±3 %) |
| Channel 1 open wire | Disconnect input 1 | `0D` then latched `1D` after 40 ms (3 runs) | ✅ |
| Channel 2 open wire | Disconnect input 2 | `0E` then latched `1E` after 40 ms (3 runs) | ✅ |
| Channel 2 shorted high | Input 2 to 5 V | Latched `1E` | ✅ (first try gave `1F`: the 5 V rail back-fed channel 1 through the divider; passed on the redo with the divider disconnected) |

Timing: the model predicts 40 ms from the first faulty frame to the latched frame. I measured 40 ms in every V2 and V3 test except one run, which wasn't reproduced. The pedal output drops to 0 in the same frame as the latch. The earlier V2 build passed all 13 of its bench tests.

### Status

Done: logic, build, and bench tests on the controller.
Still open, waiting for hardware:
- The real pedal sensor (ordered). Calibration and window limits are datasheet values until it's measured.
- The torque messages to the inverter, and a measured time from fault to zero torque against the 100 ms limit.
- A check for a frozen ADC reading.

---

## 2. CAN echo

### The task

Prove the CAN path works before writing any control logic: send a frame from a laptop, and have the VCU send the same 8 bytes back on a different ID.

### Setup

Laptop → PCAN-USB → VCU on CAN2, 500 kbit/s, 120 Ω termination. Frames are sent and logged in PCAN-View.

### How it works

1. When a frame arrives, the CAN receive callback copies the 8 data bytes into a data store and sets a `New_Message_Flag`.
2. In the main model step, an If block checks the flag. If it's set, the step sends the stored bytes on ID `0x1CFF3C65` and clears the flag.

I chose this over sending straight from the receive callback, so the CAN transmit call doesn't run inside the interrupt.

![CAN receive callback](images/can_echo_rx_callback.png)
*The receive (RxIndication) interrupt callback triggers the function() subsystem, which stores the payload and sets the flag.*

![Inside the receive function](images/can_echo_rx_function.png)
*Inside function(): the 8 data bytes (input 4) go to Received_Data, and New_Message_Flag is set to 1.*

![Main step: flag check](images/can_echo_main_step.png)
*Main step: the If block checks New_Message_Flag.*

![Echo subsystem: Can_Write on ID 0x1CFF3C65](images/can_echo_write.png)
*Inside the If action subsystem: the stored bytes are sent on 0x1CFF3C65, then the flag is cleared.*

### What I learned getting it working

- Start from something that works. I flashed the supplier's unmodified sample model first. That proved the wiring, flashing, and CAN bus before I changed anything, so later problems could only be in my changes.
- The model name matters. Saving the model under a new name broke the build (undeclared hardware symbols), because the generated hardware configuration is tied to the model name. Fix: keep the original file name and work in a separate folder. That's why the models here are named `FlexConnect_IMU_k3.slx` and `ADC_k3.slx`.
- CAN transmit hardware objects are limited. At first only the sample's frames appeared. Two transmit blocks were sharing one hardware object, and the second frame was dropped. I moved the echo to its own object.

Result: the echo was confirmed working on the bench on October 10, 2026.

---

## How the work evolved

| Version | Change |
|---|---|
| CAN echo | One version: working on the third build-and-test iteration |
| APPS V1 | Logic written as a MATLAB Function (`apps_logic.m`). Bench test: two separate supplies couldn't move together and caused false mismatches, so I chained the supply channels in series. |
| APPS V2 | Logic rebuilt from standard Simulink blocks. Passed all 13 bench tests, 40 ms latch time. |
| APPS V3 | Calibration updated for the selected sensor (channel 2 at half the slope of channel 1). Ramp, open-wire, and short-to-supply tests passed. |

---

## Repository contents

```
images/               Simulink screenshots used in this README
apps-implausibility/
  ADC_k3.slx          V3 model (APPS logic in standard Simulink blocks)
  v1-matlab-function/
    apps_logic.m      V1 logic as a MATLAB Function (reference)
  test-notes/         Raw bench test notes (V2, V3), as written in the lab
can-echo/
  FlexConnect_IMU_k3.slx   Echo model
```

Not included: the supplier's block library, sample models, and toolbox; build output; and inverter manufacturer documentation. The models reference supplier blocks, so they need the Audesse library and the NXP toolbox to open fully and build.

---

*Christophe Affinito · Vehicle Controls Developer, UNB Formula Racing · [LinkedIn](https://www.linkedin.com/in/christophe-affinito-ee)*
