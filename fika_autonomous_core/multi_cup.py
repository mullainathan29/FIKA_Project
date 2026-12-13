"""
FIKA Autonomous Workcell - Multi-Cup Serving Pipeline & Station Manager

Features:
- Modular primitives: pick_cup(id), pour_coffee(id), serve_cup(id, station_id), return_kettle().
- Optimized batch serving:
  * Kettle moves to pouring station once for Cup 1.
  * Kettle holds at pouring pose between consecutive cups (eliminating redundant round-trips).
  * Only after the final cup is served does the kettle return to the scale.
- Multi-station tracking for Dispenser (cups 1, 2, 3) and Serving positions (1, 2, 3).
"""

from enum import Enum, auto
import time
from typing import Callable, Dict, List, Optional
import numpy as np

from fika_autonomous_core.coordinator import DualArmTaskCoordinator
from fika_autonomous_core.scene import UnifiedPlanningScene


class CupStatus(Enum):
    AT_DISPENSER = auto()
    GRIPPED = auto()
    AT_POUR = auto()
    FILLED = auto()
    SERVED = auto()


class MultiCupServingPipeline:
    """Orchestrates multi-cup coffee serving batches with stationary kettle optimization."""

    def __init__(self, coordinator: DualArmTaskCoordinator):
        self.coord = coordinator
        self.scene = coordinator.scene
        self.cup_states: Dict[int, CupStatus] = {
            1: CupStatus.AT_DISPENSER,
            2: CupStatus.AT_DISPENSER,
            3: CupStatus.AT_DISPENSER,
        }
        self.kettle_at_pour: bool = False
        self.batch_history: List[Dict] = []

    def serve_batch(
        self,
        cup_ids: List[int] = [1, 2, 3],
        step_callback: Optional[Callable[[str, int, Dict], None]] = None
    ) -> bool:
        """
        Executes multi-cup serving for the requested cup sequence.
        
        Kettle is brought to pouring station once, stays ready for all requested cups,
        and returns to scale only after the last cup is served.
        """
        t_batch_start = time.time()
        print(f"\n==================================================")
        print(f"  STARTING AUTONOMOUS MULTI-CUP BATCH: Cups {cup_ids}")
        print(f"==================================================")

        # Step A: Initialize system and pick kettle
        print("\n--- PHASE 1: Initialization & Kettle Preparation ---")
        init_tasks = [1, 2, 3, 4, 5, 6]
        for tid in init_tasks:
            ok = self.coord.execute_step(tid)
            if step_callback:
                step_callback("kettle_prep", tid, self.coord.history[-1])
            if not ok:
                print(f"[ERROR] Kettle prep task {tid} failed!")
                return False

        self.kettle_at_pour = True

        # Step B: Serve each cup sequentially
        for idx, cid in enumerate(cup_ids):
            print(f"\n--- PHASE 2.{idx+1}: Serving Cup {cid} ---")
            self.cup_states[cid] = CupStatus.AT_DISPENSER

            # Pick and bring cup to pour station: Tasks 7, 8, 9, 10, 11
            for tid in [7, 8, 9, 10, 11]:
                ok = self.coord.execute_step(tid, cup_id=cid)
                if step_callback:
                    step_callback(f"cup_{cid}_prep", tid, self.coord.history[-1])
                if not ok:
                    print(f"[ERROR] Cup {cid} alignment task {tid} failed!")
                    return False
            self.cup_states[cid] = CupStatus.AT_POUR

            # Pour coffee: Task 12, 13
            for tid in [12, 13]:
                ok = self.coord.execute_step(tid, cup_id=cid)
                if step_callback:
                    step_callback(f"cup_{cid}_pour", tid, self.coord.history[-1])
                if not ok:
                    print(f"[ERROR] Pouring task {tid} for cup {cid} failed!")
                    return False
            self.cup_states[cid] = CupStatus.FILLED

            # Serve and release cup: Tasks 14, 15, 16
            for tid in [14, 15, 16]:
                ok = self.coord.execute_step(tid, cup_id=cid)
                if step_callback:
                    step_callback(f"cup_{cid}_serve", tid, self.coord.history[-1])
                if not ok:
                    print(f"[ERROR] Serving task {tid} for cup {cid} failed!")
                    return False
            self.cup_states[cid] = CupStatus.SERVED
            print(f"[SUCCESS] Cup {cid} successfully served to customer!")

        # Step C: Return kettle and finalize
        print("\n--- PHASE 3: Kettle Return & Workcell Shutdown ---")
        finish_tasks = [17, 18, 19, 20]
        for tid in finish_tasks:
            ok = self.coord.execute_step(tid)
            if step_callback:
                step_callback("shutdown", tid, self.coord.history[-1])
            if not ok:
                print(f"[ERROR] Kettle return task {tid} failed!")
                return False

        self.kettle_at_pour = False
        total_time = time.time() - t_batch_start
        print(f"\n==================================================")
        print(f"  BATCH COMPLETED: {len(cup_ids)} Cups in {total_time:.1f}s")
        print(f"==================================================")
        return True
