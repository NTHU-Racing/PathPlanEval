"""Write synthetic example inputs to examples/data/ for trying the CLI.

    python examples/make_examples.py
    python -m fsg_eval -t examples/data/oval_traj.json -c examples/data/oval_cones.json \
        --track examples/data/oval_track.json --plot examples/data/oval.png -o examples/data/oval_report.json
"""
import json
from pathlib import Path

from fsg_eval import synthetic as syn

out = Path(__file__).parent / "data"
out.mkdir(exist_ok=True)


def dump(name, obj):
    (out / name).write_text(json.dumps(obj.to_dict(), indent=1))


traj, cones, track = syn.oval()
dump("oval_traj.json", traj)
dump("oval_cones.json", cones)
dump("oval_track.json", track)

# same oval with a seam glitch and an intruding cone
traj.points[-1].yaw += 0.2
cones.cones[1].y -= 0.3                 # blue cone on the first straight, moved 0.3 m inwards
dump("oval_bad_traj.json", traj)
dump("oval_bad_cones.json", cones)

hp, hp_cones = syn.hairpin(radius=4.5, w_inner=3.9, w_outer=1.5)
dump("hairpin_fold_traj.json", hp)
dump("hairpin_fold_cones.json", hp_cones)

dump("local_prev.json", syn.arc_local())
dump("local_curr.json", syn.arc_local(lateral_shift=0.3))
(out / "no_cones.json").write_text(json.dumps({"cones": []}))
print(f"wrote examples to {out}")
