"""Generate the preregistered reference plan and streaming CSV templates."""
import argparse
import csv
from pathlib import Path

from record_calibration import FIELDS, NAMES

LOADS=(("10g",.010),("20g",.020),("30g",.030),("50g",.050),("0p5N",None),("1N",None))
POINTS=("center_mark","edge_mark","corner_mark")
G=9.80665


def generate(out):
    target=out/"trial_plan.csv"
    names=("trial_id","side","manufacturer_sample","geometry","site","load_id","target_mass_kg","target_force_N",
           "replicate","clock_source","position_x_mm","position_y_mm","probe_geometry","fixture_tare_id")
    with target.open("x",encoding="utf-8",newline="") as f:
        w=csv.DictWriter(f,fieldnames=names)
        w.writeheader()
        for side,sample in (("left","sample_1"),("right","sample_2")):
            combos=[("whole","centered_platen","zero",0.,0.)]
            combos.extend(("whole","centered_platen",label,mass,mass*G if mass is not None else (.5 if label=="0p5N" else 1.))
                          for label,mass in LOADS)
            combos.extend(("point",point,label,mass,mass*G) for point in POINTS for label,mass in LOADS[:4])
            for geom,site,load,mass,force in combos:
                for rep in range(1,6):
                    w.writerow(dict(trial_id=f"{side}_{geom}_{site}_{load}_r{rep}",side=side,manufacturer_sample=sample,
                        geometry=geom,site=site,load_id=load,target_mass_kg=mass,target_force_N=force,
                        replicate=rep,clock_source="common_monotonic_host"))
    for key,fields in FIELDS.items():
        with (out/("template_"+NAMES[key])).open("x",encoding="utf-8",newline="") as f:
            csv.DictWriter(f,fieldnames=fields).writeheader()


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out",type=Path,required=True)
    generate(p.parse_args().out.resolve(strict=True))
