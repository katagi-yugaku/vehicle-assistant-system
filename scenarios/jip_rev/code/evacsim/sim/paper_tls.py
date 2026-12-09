# =========================
# 改訂(tls_layout = "paper_xyz"、revision/IMPL_TCUR_OWN_SPEED.md §11)
# =========================
# 信号を X・Y・Z の 3 交差点だけにした net(tools/make_paper_tls_net.py で生成)を読み込んだ後、
# 3 交差点の "paper" プログラムの秒数を tls_green_s / tls_yellow_s に合わせる。
# 現示は 4 つ(現示 1 の青・黄、現示 2 の青・黄)。state は生成時に linkIndex から作ってある。
from __future__ import annotations

import traci

PAPER_PROGRAM_ID = "paper"


def apply_paper_tls(tls_ids, green_s: float, yellow_s: float) -> None:
    all_ids = tuple(traci.trafficlight.getIDList())
    if set(all_ids) != set(tls_ids):
        raise RuntimeError(f"paper_xyz: traffic lights in net = {all_ids}, expected {tuple(tls_ids)}")
    for tls_id in tls_ids:
        if traci.trafficlight.getProgram(tls_id) != PAPER_PROGRAM_ID:
            raise RuntimeError(f"paper_xyz: {tls_id} runs program {traci.trafficlight.getProgram(tls_id)!r}")
        logic = [lg for lg in traci.trafficlight.getAllProgramLogics(tls_id)
                 if lg.programID == PAPER_PROGRAM_ID][0]
        if len(logic.phases) != 4:
            raise RuntimeError(f"paper_xyz: {tls_id} has {len(logic.phases)} phases (expected 4)")
        phases = []
        for i, ph in enumerate(logic.phases):
            dur = float(green_s if i % 2 == 0 else yellow_s)
            phases.append(traci.trafficlight.Phase(dur, ph.state, dur, dur))
        new_logic = traci.trafficlight.Logic(PAPER_PROGRAM_ID, 0, 0, phases)
        traci.trafficlight.setProgramLogic(tls_id, new_logic)
        traci.trafficlight.setProgram(tls_id, PAPER_PROGRAM_ID)
        traci.trafficlight.setPhase(tls_id, 0)
    print("[RUN_CONFIG_NOTE] traffic_lights=" + ",".join(all_ids)
          + f" program={PAPER_PROGRAM_ID} green={green_s} yellow={yellow_s} cycle={2 * (green_s + yellow_s)}")
