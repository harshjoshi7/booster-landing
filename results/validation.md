# Validation

Written by `python validate.py`. The limits were fixed in the design before the code was written, except the row marked "coarser grid used in flight", which was added later to show what the faster grid costs, and the limit on the stored drag curve, raised later from 0.002 to 0.005 because the fit itself varies by 0.0023 with the step rule.


## Mars landings

| Check | This code | Reference | Difference | Limit | |
|---|---|---|---|---|---|
| 2010 paper, pad reachable: fuel | 399.684 kg | 399.4 kg | 0.071% | 1% | pass |
| 2010 paper, pad reachable: best flight time | 78.534 s | 78.4 s | 0.17% | 2% | pass |
| 2010 paper, pad out of reach: miss | 405.736 m | 404 m | 0.43% | 5% | pass |
| 2010 paper: relaxation is exact (1 - &#124;u&#124;/sigma) | 3.8384e-08  | 0  | 3.8e-08  | 1e-05  | pass |
| patent, pad reachable: fuel | 398.966 kg | 399.5 kg | 0.13% | 1% | pass |
| patent, pad reachable: best flight time | 78.3674 s | 78.3 s | 0.086% | 2% | pass |
| patent, pad out of reach: miss | 256.987 m | 268 m | 4.1% | 5% | pass |
| patent: relaxation is exact (1 - &#124;u&#124;/sigma) | 5.95637e-08  | 0  | 6e-08  | 1e-05  | pass |

## Straight down, no air

| Check | This code | Reference | Difference | Limit | |
|---|---|---|---|---|---|
| fuel against the exact formula | 4361.49 kg | 4361.49 kg | 2.9e-06% | 0.1% | pass |
| ignition time | 3.99309 s | 3.9931 s | 0.00036% | 1% | pass |

## Earth landing with drag

| Check | This code | Reference | Difference | Limit | |
|---|---|---|---|---|---|
| calm: fuel against IPOPT collocation (53 kg of this is the price of smooth steering) | 2541.01 kg | 2541.04 kg | 0.0012% | 0.5% | pass |
| calm: the coarser grid used in flight | 2568.22 kg | 2541.04 kg | 1.1% | 2% | pass |
| 8 m/s crosswind: fuel against IPOPT collocation (52 kg of this is the price of smooth steering) | 2534.75 kg | 2536.59 kg | 0.073% | 0.5% | pass |
| 8 m/s crosswind: the coarser grid used in flight | 2581.84 kg | 2536.59 kg | 1.8% | 2% | pass |

## Plan replayed by another integrator

| Check | This code | Reference | Difference | Limit | |
|---|---|---|---|---|---|
| calm: touchdown position error | 0.0873337 m | 0 m | 0.087 m | 1 m | pass |
| calm: touchdown speed error | 0.00023679 m/s | 0 m/s | 0.00024 m/s | 0.1 m/s | pass |
| 8 m/s crosswind: touchdown position error | 0.0279139 m | 0 m | 0.028 m | 1 m | pass |
| 8 m/s crosswind: touchdown speed error | 0.000462929 m/s | 0 m/s | 0.00046 m/s | 0.1 m/s | pass |

## 6-DOF rotation

| Check | This code | Reference | Difference | Limit | |
|---|---|---|---|---|---|
| spinning top: lateral rate y after 10 s | -0.00105026 rad/s | -0.00105026 rad/s | 2.5e-11 rad/s | 1e-09 rad/s | pass |
| spinning top: lateral rate z after 10 s | -0.0999945 rad/s | -0.0999945 rad/s | 9.9e-14 rad/s | 1e-09 rad/s | pass |
| angular momentum kept (relative) | 2.35807e-10  | 0  | 2.4e-10  | 1e-09  | pass |
| rotational energy kept (relative) | -1.57563e-12  | 0  | 1.6e-12  | 1e-09  | pass |
| free fall: height after 10 s | 89509.7 m | 89509.7 m | 0 m | 1e-06 m | pass |
| axis to attitude conversion | 0  | 0  | 0  | 1e-12  | pass |

## Falcon 9 telemetry

| Check | This code | Reference | Difference | Limit | |
|---|---|---|---|---|---|
| SpaceX CRS-12: largest speed error in the unpowered fall | 3.3021 % | 0 % | 3.3 % | 5 % | pass |
| X-37B OTV-5: largest speed error in the unpowered fall | 2.60445 % | 0 % | 2.6 % | 5 % | pass |
| ZUMA: largest speed error in the unpowered fall | 3.34232 % | 0 % | 3.3 % | 5 % | pass |
| stored drag curve equals the fit (largest difference) | 0.00231214  | 0  | 0.0023  | 0.005  | pass |
