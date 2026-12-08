from pathlib import Path
import importlib.util
source = Path("evidence/pcb-review-models.py")
spec = importlib.util.spec_from_file_location("case_geometry", source)
cad = importlib.util.module_from_spec(spec)
spec.loader.exec_module(cad)
out = Path("nose-imu-20261208")
seat_y=-6.15
pin_tip_y=seat_y-6
for number, mm in ((5,"C46061678"),):
    part=cad.Step()
    for k in range(number):
        px=(k-(number-1)/2)*2.54
        profile=cad.rect(px-1.17,seat_y,px+1.17,seat_y+2.50)
        part.prism(f"Insulating block {k+1}",profile,.06,2.50,"black")
        # 0.64 square mating pin, long planar shaft, dogleg and 2.30 mm flat solder tail.
        gold_profile=[
            (pin_tip_y,1.02),(pin_tip_y+.24,.85),(-2.55,.85),(-1.15,0),
            (1.15,0),(1.15,.64),(-.99,.64),(-2.38,1.49),(pin_tip_y+.24,1.49),(pin_tip_y,1.32),
        ]
        part.prism(f"Horizontal pin {k+1}",gold_profile,px-.32,px+.32,"gold",vertical_axis=0)
    part.write(out/f"HX-PZ254-{number}P-WT-{mm}.step",f"Hanxia {mm} mechanical model")
