# Bench report: `standard` drive

40 s drive, seed 1, contact bounce 15 ms. **26 of 26 checks passed.**

| Check | Rule | Limit | Measured | Result |
|---|---|---|---|---|
| dip on -> dip_lit | R1, R5 | <= 120 ms | 70 ms | PASS |
| stalk left -> left_lit | R1, R4 | <= 120 ms | 70 ms | PASS |
| hazard -> hazard_on | R1, R2 | <= 120 ms | 71 ms | PASS |
| hazard -> hazard_off | R2 | <= 120 ms | 70 ms | PASS |
| mil on -> check_engine | R9 | <= 120 ms | 21 ms | PASS |
| mil off -> check_engine_off | R9 | <= 120 ms | 20 ms | PASS |
| ecu drop -> ecu_fault_dashes | R7, R13 | <= 200 ms | 121 ms | PASS |
| ecu ok -> ecu_values_back | R8 | <= 150 ms | 70 ms | PASS |
| ecu corrupt -> ecu_fault_dashes | R6, R7 | <= 200 ms | 121 ms | PASS |
| ecu ok -> ecu_values_back | R8 | <= 150 ms | 120 ms | PASS |
| ecu freeze -> ecu_fault_dashes | R6, R7 | <= 200 ms | 121 ms | PASS |
| ecu ok -> ecu_values_back | R8 | <= 150 ms | 70 ms | PASS |
| ecu implausible -> ecu_fault_dashes | R6 | <= 200 ms | 121 ms | PASS |
| ecu ok -> ecu_values_back | R8 | <= 150 ms | 71 ms | PASS |
| mark GNSS jumps 40 m -> pos_amber | R12 (nav DEGRADED) | <= 1500 ms | 121 ms | PASS |
| mark GNSS jump ends -> pos_ok | R12 | <= 3000 ms | 2121 ms | PASS |
| inputs drop -> input_fault | R10 | <= 200 ms | 121 ms | PASS |
| inputs ok -> inputs_back | R1, R10 | <= 150 ms | 70 ms | PASS |
| imu drop -> pos_red | R12 (nav UNAVAILABLE) | <= 400 ms | 121 ms | PASS |
| imu ok -> pos_ok | nav aligns again (M13) | <= 3000 ms | 1121 ms | PASS |
| one press of a bouncing button toggles the hazards once | R1, R2 | 0 bad frames | 0 of 72 | PASS |
| an implausible speed never reaches the needle | R6, R13 | 0 bad frames | 0 of 1599 | PASS |
| speed needle follows the vehicle | R6, R13 | <= 1.0 km/h | max 0.09 km/h on 1344 frames | PASS |
| nav aligns from GNSS | M13 | <= 3.0 s | 1.3 s | PASS |
| nav position error (no faults) | M2-M6 | RMSE <= 1.0 m | RMSE 0.56 m on 266 poses | PASS |
| 40 m GNSS jump does not pull the estimate | M5 | max <= 2.0 m | max 0.22 m | PASS |

Reaction times are measured on the bus: from the first frame the bench sends after the action to the first CLUSTER frame that shows the result. The core sends CLUSTER frames every 50 ms, so each time is accurate to about one frame.
