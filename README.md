# Land the booster

![The booster comes down on the drone ship with its legs out, seen in the game](docs/game-touchdown.jpg)

A rocket booster falls at 800 km/h with its engine off, lights one engine at the last moment and stops on a pad or a ship. The engine is too strong to hover, so there are only a few seconds in which lighting it works. In the browser you fly that landing yourself, in a full 6-degree-of-freedom simulation, next to a computer that lands with the least propellant.

**Live page: https://harshjoshi7.github.io/booster-landing/**

| | |
|---|---|
| ![The start page with five missions](docs/game-home.jpg) | ![A ring closes on an orange band around the falling booster: now is the time to light the engine](docs/game-ring.jpg) |
| ![The result: your light trail beside the computer's, with stars and a table](docs/game-result.jpg) | ![The planner page saying that no landing meets the limits](docs/nolanding.png) |

## Play

- **One button.** You pick the moment to light the engine. The computer steers and sets the thrust.
- **Full control.** You also steer, and hold the throttle up or let it drop to its lowest setting (space, arrow keys, or two thumbs on a phone).
- **The ring is real.** Its outer edge is the height needed to stop at the lowest throttle, its inner edge the height needed at full thrust. Both are worked out from the present speed, mass and drag.
- **The pale blue booster is the computer.** It flies the same start in the same wind.
- **Plan your own landing.** Drag the start point and the wind, let the planner find a landing in your browser, then fly it yourself. If no landing exists inside the limits, it says so and tells you what would help.

## What it shows

| Question | Answer |
|---|---|
| Does the planner find the true minimum? | Within 0.1% of the propellant found by an independent optimiser (IPOPT), with drag and with an 8 m/s crosswind |
| Does it match published landings? | Two Mars landing cases: propellant within 0.2%, and the miss distance when the pad is out of reach within 5% |
| Is the drag realistic? | Predicts the speed of three real Falcon 9 falls within 3.4% |
| How well does it land with things going wrong? | 200 random flights with wrong forecasts, gusts, thrust, drag and navigation errors: half stop within 3.5 m of the centre and 95% within 18.6 m |
| Does it always work? | No. 178 of the 200 meet every limit I set. The other 22 also touch down, all below 8 m/s, but too far off, too fast sideways, too hard or too tilted, and one misses the ship |

![Touchdown points and how far they are from the centre](docs/scatter.png)

The drag curve comes from real Falcon 9 webcast telemetry. It was fitted on four landings and then predicted three others:

![Speed against altitude for three landings, measured and predicted](docs/telemetry.png)

Every check, with its reference and its limit, is in [results/validation.md](results/validation.md).

## Two findings

- **Tilting towards the pad can push the booster away from it.** Near the start of the burn the air force on the long body is as large as the sideways part of the thrust and points the other way. A planner without aerodynamics steers the wrong way there.
- **Re-planning for the least propellant every second loses the booster.** Each new plan sits on its limits and leaves nothing for corrections. With that setting at least 5 of 20 test flights were lost. The re-plans now weigh gentle steering six times more than the first plan does.

## Land your own rocket

Choose "Your own" in the planner to land stage 1 of a two-stage design from my [rocket engine sizing](https://github.com/harshjoshi7/rocket-engine-sizing) project, or load one of its configuration files. The example design has one 1.8 MN engine on a 5.4 t stage. At its lowest throttle that engine pushes with 16.7 times the empty weight, so the burn lasts 0.6 s and the stage hits the deck at about 20 m/s. Split into nine engines, it lands. Keeping the landing propellant costs about 57 kg of its 5,000 kg payload. That leaves out the mass of legs and fins and the entry burn, which would cost more.

## How it works

1. **Planner** (`boosterlanding/planner.py`). A point mass with drag, body lift and wind, in two phases: an unpowered fall steered by tilting the body, then the burn. The equations are linearised around the last answer, a convex problem is solved for a better one, and this repeats until it settles (successive convexification). The solver is [Clarabel](https://clarabel.org). Limits: thrust range, tilt, turn rate, and angle to the air multiplied by dynamic pressure.
2. **Vehicle** (`boosterlanding/sixdof.py`). A rigid body with changing mass, a gimballed engine, grid fins and cold-gas thrusters.
3. **Flight** (`boosterlanding/flight.py`). Follows the plan and re-plans every 1 s in the fall and every 0.5 s in the burn. It measures how far the air force is from the forecast and feeds that to the next plan. The last 2.5 s hold the constant deceleration that ends at the deck, because the engine cannot throttle low enough to hover.
4. **Browser** (`web/js/`). `game.js` is the game, `pilot.js` the flight with a person at the controls, `lab.js` the planner page. The planner and the vehicle are a line-by-line port with Clarabel compiled to WebAssembly. It gives the same propellant as the Python code to within 0.01% on every test case.

## Run it

```
pip install -r requirements.txt
python validate.py                              # about 2 minutes, writes results/validation.md
python -m pytest                                # the same checks and more, as tests
node --test tests/js/parity.test.mjs            # browser code against Python (Node 22)
node --test tests/js/game.test.mjs              # every mission can be landed
node tools/make_missions.mjs                    # flies the computer's landings again
python -m boosterlanding.montecarlo 200 210     # ten more random flights
python -m http.server -d web                    # then open http://localhost:8000
```

## What is assumed, and what is left out

- **Vehicle.** Thrust, throttle range and diameter are from the Falcon User's Guide. Dry mass (22.2 t), length and specific impulse are widely quoted but not official. Mass distribution, fin area, fin slope, thruster torque and the 27 t used to turn drag per mass into drag are my assumptions.
- **Telemetry** is read off webcasts, with altitude rounded to 100 m. It gives speed and height, not position, so it checks drag and nothing else.
- **Below Mach 0.9** the drag curve is held constant, because the telemetry ends there.
- **The planner is a local optimiser.** It starts from two guesses and keeps the better one. On the two cases checked it matched an independent optimiser, but that is not a proof for every case. The grid used in flight burns up to 1.8% more than the fine grid.
- **Smooth steering costs about 53 kg** of propellant (2%) against a plan with no penalty on it.
- **Left out:** engine start-up transients beyond a 0.15 s lag, propellant slosh, ship motion, ground effect, hot plume and air interaction, structural bending, and what the legs do after contact. The fall starts after the entry burn.
- **The random errors and the limits for a good landing** (17 m, 6 m/s down, 2.5 m/s sideways, 10° tilt) are my own choices, listed in `boosterlanding/montecarlo.py`.
- **In the game**, three engine starts, the help with steering and the limits for a safe landing (6 m/s down, 4 m/s sideways, 12° tilt) are my choices. After an early start that stops the booster in mid-air, the engine switches off.
- **The sea, sky, clouds, smoke, fire, sound and light trail are for show.** Positions and attitudes come from the simulated flight.

## Sources

- B. Açıkmeşe and S. Ploen, "Convex Programming Approach to Powered Descent Guidance for Mars Landing", *Journal of Guidance, Control, and Dynamics* 30(5), 2007.
- L. Blackmore, B. Açıkmeşe and D. Scharf, "Minimum-Landing-Error Powered-Descent Guidance for Mars Landing Using Convex Optimization", *Journal of Guidance, Control, and Dynamics* 33(4), 2010. The paper prints a fuel-flow constant of 4.53e-4 s/m, but its results need 5.09e-4, which is what a 27° engine cant gives. The 27° is my inference.
- M. Szmuk, T. Reynolds and B. Açıkmeşe, "Successive Convexification for Real-Time Six-Degree-of-Freedom Powered Descent Guidance with State-Triggered Constraints", *Journal of Guidance, Control, and Dynamics* 43(8), 2020.
- SpaceX, *Falcon User's Guide*.
- [shahar603/Telemetry-Data](https://github.com/shahar603/Telemetry-Data), public domain.
- *U.S. Standard Atmosphere, 1976*.

## Licence

MIT, see [LICENSE](LICENSE). Bundled code and fonts keep their own licences, listed in [THIRD_PARTY.md](THIRD_PARTY.md).
