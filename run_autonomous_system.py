#!/usr/bin/env python3
"""
FIKA Autonomous Workcell - Master Autonomous System CLI

Execution Modes:
  python3 run_autonomous_system.py --gui --auto           # Full autonomous run with 3D visualization
  python3 run_autonomous_system.py --gui --step           # Interactive step-by-step verification
  python3 run_autonomous_system.py --multi-cup 1 2 3      # Multi-cup batch pipeline (kettle holds at pour)
  python3 run_autonomous_system.py --benchmark            # Run quantitative benchmark vs demonstration
"""

import argparse
import sys
import time
from pathlib import Path
import numpy as np

# Add project root to sys.path
PROJECT_ROOT = Path(__file__).resolve().parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from fika_autonomous_core.benchmark import BenchmarkEngine
from fika_autonomous_core.config import RECORDED_JSON_PATH
from fika_autonomous_core.coordinator import DualArmTaskCoordinator
from fika_autonomous_core.multi_cup import MultiCupServingPipeline
from fika_autonomous_core.scene import UnifiedPlanningScene
from fika_autonomous_core.visualizer import WorkcellVisualizer


def run_interactive(gui: bool = True, step_by_step: bool = False, cup_id: int = 1):
    print("==============================================================================")
    print("        FIKA WORKCELL - AUTONOMOUS COLLISION-AWARE SERVING SYSTEM            ")
    print("==============================================================================")
    print(f"Mode          : {'Step-by-Step Interactive' if step_by_step else 'Continuous Autonomous'}")
    print(f"Visualization : {'PyBullet 3D GUI' if gui else 'Headless'}")
    print(f"Target Cup    : Cup {cup_id}")
    print("------------------------------------------------------------------------------")

    scene = UnifiedPlanningScene(gui=gui)
    coord = DualArmTaskCoordinator(scene)
    vis = WorkcellVisualizer(scene) if gui else None

    try:
        for tid in range(1, 21):
            desc = coord.get_task_description(tid)
            if step_by_step:
                user_input = input(f"\n[Task {tid:02d}/20] {desc}\n[Enter: execute, s: skip, q: quit] > ").strip().lower()
                if user_input == "q":
                    print("Aborted by user.")
                    break
                elif user_input == "s":
                    print(f"Skipping task {tid}.")
                    continue

            ok = coord.execute_step(tid, cup_id=cup_id)
            rec = coord.history[-1]
            status = "[DONE]" if ok else "[FAILED]"
            clr = rec.get("min_clearance_mm", 0.0)
            arm = rec.get("arm", "")
            print(f"  {status} Task {tid:02d}: {desc} (clearance: {clr:.1f}mm, arm: {arm})")

            if vis:
                vis.draw_tcp_markers()
                vis.display_status_banner(tid, desc, clr, rec.get("state", ""))
                time.sleep(0.05)

            if not ok:
                print(f"[FATAL] Task {tid} reported error: {rec.get('error')}")
                break

        print("\n==============================================================================")
        print("                         SEQUENCE EXECUTION FINISHED                          ")
        print("==============================================================================")
        if gui:
            print("Visualizer open. Press Ctrl+C or Enter to exit.")
            try:
                input()
            except KeyboardInterrupt:
                pass

    finally:
        scene.close()


def run_multi_cup(cup_ids: list, gui: bool = False):
    scene = UnifiedPlanningScene(gui=gui)
    coord = DualArmTaskCoordinator(scene)
    pipeline = MultiCupServingPipeline(coord)
    vis = WorkcellVisualizer(scene) if gui else None

    def callback(phase, tid, record):
        if vis:
            vis.draw_tcp_markers()
            vis.display_status_banner(tid, record["description"], record.get("min_clearance_mm", 0.0), record["state"])
            time.sleep(0.04)

    try:
        pipeline.serve_batch(cup_ids=cup_ids, step_callback=callback)
    finally:
        scene.close()


def run_benchmark():
    print("\nRunning comprehensive quantitative benchmark comparison...")
    scene = UnifiedPlanningScene(gui=False)
    bench = BenchmarkEngine(scene)
    report = bench.generate_comparison_report()
    print(report)
    scene.close()


def main():
    parser = argparse.ArgumentParser(description="FIKA Autonomous Coffee Serving Workcell")
    parser.add_argument("--gui", action="store_true", help="Launch interactive 3D PyBullet visualizer")
    parser.add_argument("--step", action="store_true", help="Run in step-by-step interactive mode")
    parser.add_argument("--auto", action="store_true", help="Run full 20-task continuous autonomous cycle")
    parser.add_argument("--multi-cup", nargs="+", type=int, help="Run multi-cup batch pipeline (e.g. --multi-cup 1 2 3)")
    parser.add_argument("--benchmark", action="store_true", help="Run quantitative evaluation & comparison table")

    args = parser.parse_args()

    if args.benchmark:
        run_benchmark()
    elif args.multi_cup:
        run_multi_cup(cup_ids=args.multi_cup, gui=args.gui)
    else:
        run_interactive(gui=args.gui, step_by_step=args.step)


if __name__ == "__main__":
    main()
