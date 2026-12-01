"""Convert a solved SatEX plan into TI-RSLK MAX Odometry-project control signals.

The planner models a holonomic point robot in problem units (meters); the RSLK
is a differential-drive (unicycle) robot. This bridge executes the plan as
waypoint tracking: for each plan segment it aligns the heading, then drives
the axis-aligned decomposition of the segment using the Odometry stack's own
goal-seeking primitives (ForwardUntilX/Y, SoftLeftUntilTh). Waypoint geometry
is preserved; the plan's timing and straight-line inter-sample path are not.

Unit conventions of the Odometry stack (inc/odometry.h):
  position: 0.0001 cm      (1 m = 1,000,000 units)
  theta:    2*pi/16384 rad (East = 0, North = +4096, CCW positive)
  PWM duty: 0..14998       (MotorFast/MotorSlow, out of 15000)
  wheels:   N = 360 counts/rotation, C = 219910 circumference, W = 140000 base
  tolerance XYTOLERANCE = 10000 (1 cm), THETATOLERANCE = 4096/90 (1 deg)

Usage (from planning/satex-modern):
  uv run python tools/rslk_bridge.py --results results/simple-reach
  uv run python tools/rslk_bridge.py --results results/reach-avoid --speed 0.2
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np

from satex.models import Problem
from satex.planner import PlanResult

ODO_PER_M = 1_000_000
THETA_PER_REV = 16_384
N_COUNTS = 360
C_ODO = 219_910
W_ODO = 140_000
XY_TOL = 10_000
THETA_TOL = 4096 // 90
EAST = 0


def meters_to_odo(value: float) -> int:
    return int(round(value * ODO_PER_M))


def rad_to_theta(radians: float) -> int:
    units = int(round(radians / (2 * math.pi) * THETA_PER_REV)) % THETA_PER_REV
    return units - THETA_PER_REV if units >= THETA_PER_REV // 2 else units


def theta_to_deg(units: int) -> float:
    return units / THETA_PER_REV * 360.0


def straight_ticks(distance_odo: int) -> int:
    return int(round(distance_odo * N_COUNTS / C_ODO))


def turn_ticks(left_units: int) -> int:
    arc_odo = left_units / THETA_PER_REV * 2 * math.pi * W_ODO
    return int(round(arc_odo * N_COUNTS / C_ODO))


def ticks_to_seconds(ticks: int, speed_mps: float) -> float:
    return ticks * (C_ODO / N_COUNTS) / ODO_PER_M / speed_mps if speed_mps > 0 else 0.0


def legs_for_segment(a: np.ndarray, b: np.ndarray) -> list[dict]:
    """Axis-aligned legs: turn to a compass heading, drive one coordinate."""
    dx, dy = b - a
    legs = []
    if abs(dy) * ODO_PER_M > XY_TOL:
        legs.append({"axis": "y", "theta": rad_to_theta(math.copysign(math.pi / 2, dy)),
                     "goal_odo": meters_to_odo(float(b[1]))})
    if abs(dx) * ODO_PER_M > XY_TOL:
        legs.append({"axis": "x", "theta": EAST if dx > 0 else rad_to_theta(math.pi),
                     "goal_odo": meters_to_odo(float(b[0]))})
    return legs


def build_commands(problem: Problem, result: PlanResult, positions: np.ndarray,
                   goal_margin_odo: int) -> tuple[list[dict], list[str]]:
    if len(problem.robots) != 1:
        raise SystemExit(f"The RSLK bridge executes one differential-drive robot; "
                         f"this plan has {len(problem.robots)}.")
    if result.status != "sat":
        raise SystemExit(f"Plan status is {result.status!r}; only sat plans can be executed.")
    notes: list[str] = []
    if result.mode == "lasso":
        notes.append("Lasso plan: only the acyclic prefix is executed; the periodic cycle is not.")

    limit = result.loop_start if result.mode == "lasso" else len(positions)
    all_legs = [leg for k in range(limit - 1) for leg in legs_for_segment(positions[k], positions[k + 1])]
    initial_theta = all_legs[0]["theta"] if all_legs else EAST

    commands: list[dict] = [{
        "type": "init",
        "x_odo": meters_to_odo(float(positions[0][0])),
        "y_odo": meters_to_odo(float(positions[0][1])),
        "theta": initial_theta,
    }]
    current_theta = initial_theta
    final_leg_index = len(all_legs) - 1
    for index, leg in enumerate(all_legs):
        left = (leg["theta"] - current_theta) % THETA_PER_REV
        if min(left, THETA_PER_REV - left) > THETA_TOL:
            commands.append({
                "type": "turn",
                "target_theta": leg["theta"],
                "left_units": left,
                "left_degrees": round(theta_to_deg(left), 1),
                "left_wheel_ticks": 0,
                "right_wheel_ticks": turn_ticks(left),
            })
        goal = leg["goal_odo"]
        if index == final_leg_index and goal_margin_odo:
            step_axis = leg["axis"]
            previous = commands[0]["x_odo" if step_axis == "x" else "y_odo"]
            for earlier in commands:
                if earlier["type"] == f"forward_{step_axis}":
                    previous = earlier["goal_odo"]
            goal += goal_margin_odo if goal >= previous else -goal_margin_odo
            notes.append("Final goal shifted 1 cm into the travel direction so the 1 cm "
                         "XYTOLERANCE stop window stays inside the target region.")
        commands.append({"type": f"forward_{leg['axis']}", "goal_odo": goal,
                         "goal_m": round(goal / ODO_PER_M, 4)})
        current_theta = leg["theta"]
    commands.append({"type": "stop"})

    x_odo, y_odo = commands[0]["x_odo"], commands[0]["y_odo"]
    for command in commands:
        if command["type"] == "forward_x":
            command["distance_odo"] = abs(command["goal_odo"] - x_odo)
            command["wheel_ticks"] = straight_ticks(command["distance_odo"])
            x_odo = command["goal_odo"]
        elif command["type"] == "forward_y":
            command["distance_odo"] = abs(command["goal_odo"] - y_odo)
            command["wheel_ticks"] = straight_ticks(command["distance_odo"])
            y_odo = command["goal_odo"]
    return commands, notes


def render_c(problem: Problem, commands: list[dict], fast: int, slow: int) -> str:
    init = commands[0]
    lines = [
        f"// Generated by tools/rslk_bridge.py from the SatEX '{problem.name}' plan.",
        "// Drop into the RSLK MAX Odometry project (replaces OdometryTestMain.c).",
        "// Positions in 0.0001 cm, angles in 2*pi/16384 rad units.",
        "// Calibrate N D W C in inc/odometry.h for your robot before trusting distances.",
        "#include <stdint.h>",
        '#include "msp.h"',
        "#include <stdio.h>",
        '#include "../inc/UART0.h"',
        '#include "../inc/LaunchPad.h"',
        '#include "../inc/bump.h"',
        '#include "../inc/clock.h"',
        '#include "../inc/TimerA1.h"',
        '#include "../inc/Motor.h"',
        '#include "../inc/Tachometer.h"',
        '#include "../inc/SSD1306_I2C.h"',
        '#include "../inc/odometry.h"',
        '#include "../inc/blinker.h"',
        "",
        "extern int32_t MyX,MyY;               // position in 0.0001cm",
        "extern int32_t MyTheta;               // direction units 2*pi/16384 radians",
        "extern enum RobotState Action;",
        "uint32_t result;",
        "int main(void){",
        "  Clock_Init48MHz();",
        "  Bump_Init();",
        "  UART0_Initprintf();    // 115200 bps",
        "  LaunchPad_Init();",
        "  Motor_Init();",
        "  Motor_Stop(); Action = ISSTOPPED;",
        "  Blinker_Init();",
        f"  Odometry_Init({init['x_odo']},{init['y_odo']},{init['theta']}); // plan start pose",
        "  Tachometer_Init();",
        "  TimerA1_Init(&UpdatePosition,20000); // odometry update every 40ms",
        "  SSD1306_Init(SSD1306_SWITCHCAPVCC);",
        "  SSD1306_Clear();",
        '  SSD1306_SetCursor(0,0); SSD1306_OutString("RSLK 1.1, Valvano");',
        f'  SSD1306_SetCursor(0,1); SSD1306_OutString("SatEX {problem.name}");',
        '  SSD1306_SetCursor(0,4); SSD1306_OutString("Hit bump to start");',
        "  WaitUntilBumperTouched();",
        f"  Odometry_SetPower({fast},{slow});",
        f"  Odometry_Init({init['x_odo']},{init['y_odo']},{init['theta']}); // re-anchor after bumper",
    ]
    for command in commands[1:-1]:
        if command["type"] == "turn":
            lines.append(f"  result = SoftLeftUntilTh({command['target_theta']}); "
                         f"Display(); // {command['left_degrees']:+.0f} deg left")
        elif command["type"] == "forward_x":
            lines.append(f"  result = ForwardUntilX({command['goal_odo']}); "
                         f"Display(); // x = {command['goal_m']} m")
        elif command["type"] == "forward_y":
            lines.append(f"  result = ForwardUntilY({command['goal_odo']}); "
                         f"Display(); // y = {command['goal_m']} m")
        else:
            continue
        lines += [
            "  if(result){ Motor_Stop(); Action = ISSTOPPED;",
            '    SSD1306_SetCursor(0,6); SSD1306_OutString("Fault"); SSD1306_OutUDec(result);',
            "    StopUntilBumperTouched(); }",
        ]
    lines += [
        "  Motor_Stop(); Action = ISSTOPPED; Display();",
        "  StopUntilBumperTouched();",
        "  while(1){}",
        "}",
    ]
    return "\n".join(lines) + "\n"


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--results", type=Path, default=Path("results/simple-reach"),
                        help="directory containing problem.json and result.json")
    parser.add_argument("--output", type=Path, default=None,
                        help="output directory (default: <results>/rslk)")
    parser.add_argument("--fast", type=int, default=4000, help="MotorFast PWM level, 0..14998")
    parser.add_argument("--slow", type=int, default=2000, help="MotorSlow PWM level, 0..14998")
    parser.add_argument("--speed", type=float, default=0.2,
                        help="measured straight speed in m/s at the fast duty (duration estimates)")
    args = parser.parse_args()

    problem = Problem.load(args.results / "problem.json")
    result = PlanResult.from_dict(json.loads((args.results / "result.json").read_text()))
    robot = problem.robots[0]
    positions = np.asarray(result.states[robot.name])[:, list(robot.dynamics.position_indices)]
    commands, notes = build_commands(problem, result, positions, XY_TOL)

    turn_speed = args.speed * args.slow / args.fast if args.fast else 0.0
    total_ticks, total_seconds = 0, 0.0
    print(f"RSLK MAX Odometry control signals for '{problem.name}' "
          f"(fast={args.fast}, slow={args.slow}, assumed speed={args.speed} m/s)\n")
    print(f"{'#':>2}  {'Odometry-stack command':<44}{'ticks L/R':>13}{'est time':>9}")
    for index, command in enumerate(commands):
        if command["type"] == "init":
            print(f"{index:>2}  Odometry_Init(x={command['x_odo']}, y={command['y_odo']}, "
                  f"th={command['theta']})")
        elif command["type"] == "turn":
            seconds = ticks_to_seconds(command["right_wheel_ticks"], turn_speed)
            total_ticks += command["right_wheel_ticks"]
            total_seconds += seconds
            print(f"{index:>2}  SoftLeftUntilTh({command['target_theta']})  "
                  f"/* {command['left_degrees']:+.0f} deg left */"
                  f"{command['left_wheel_ticks']:>7}/{command['right_wheel_ticks']:<5}"
                  f"{seconds:8.1f}s")
        elif command["type"] in ("forward_x", "forward_y"):
            seconds = ticks_to_seconds(command["wheel_ticks"], args.speed)
            total_ticks += 2 * command["wheel_ticks"]
            total_seconds += seconds
            axis = command["type"][-1].upper()
            print(f"{index:>2}  ForwardUntil{axis}({command['goal_odo']})  "
                  f"/* {command['goal_m']} m */"
                  f"{command['wheel_ticks']:>7}/{command['wheel_ticks']:<5}"
                  f"{seconds:8.1f}s")
        else:
            print(f"{index:>2}  Motor_Stop()")
    print(f"\nExpected encoder ticks (both wheels): {total_ticks}, "
          f"estimated execution time: {total_seconds:.1f}s")

    controls = np.asarray(result.controls[robot.name])
    plan_speed = float(np.abs(controls).max()) if controls.size else 0.0
    if plan_speed > args.speed:
        notes.append(f"Plan velocity {plan_speed:.2f} m/s exceeds the assumed robot speed "
                     f"{args.speed} m/s: waypoint geometry is preserved, the plan's sampling "
                     f"timing is not (execution is distance-terminated, not clock-driven).")
    if robot.terminal_state is not None:
        notes.append("Plan has a terminal-state mask (e.g. zero final velocity); the Odometry "
                     "stack only stops the motors, it does not servo velocity to zero.")
    notes.append("The RSLK is nonholonomic: non-axis-aligned plan segments execute as "
                 "L-shaped turn-drive-turn paths between the same waypoints.")
    notes.append("Odometry goal-seeking is open-loop PWM terminated by encoder odometry: "
                 "wheel slip and drift are unmodeled; stops land within 1 cm / 1 deg tolerances.")
    print("\nCaveats:")
    for note in dict.fromkeys(notes):
        print(f"  - {note}")

    output = args.output or args.results / "rslk"
    output.mkdir(parents=True, exist_ok=True)
    (output / "OdometrySimpleReach.c").write_text(render_c(problem, commands, args.fast, args.slow),
                                                  encoding="utf-8")
    payload = {
        "problem": problem.name,
        "constants": {"N": N_COUNTS, "C_odo": C_ODO, "W_odo": W_ODO, "odo_per_m": ODO_PER_M,
                      "theta_per_rev": THETA_PER_REV, "xy_tolerance": XY_TOL,
                      "theta_tolerance": THETA_TOL},
        "power": {"fast": args.fast, "slow": args.slow, "measured_speed_mps": args.speed},
        "commands": commands,
        "estimated_total_ticks": total_ticks,
        "estimated_total_seconds": round(total_seconds, 1),
        "notes": list(dict.fromkeys(notes)),
    }
    (output / "rslk_commands.json").write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    print(f"\nWrote {output / 'OdometrySimpleReach.c'}")
    print(f"Wrote {output / 'rslk_commands.json'}")


if __name__ == "__main__":
    main()
