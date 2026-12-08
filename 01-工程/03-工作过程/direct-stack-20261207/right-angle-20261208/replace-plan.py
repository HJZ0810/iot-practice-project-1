from pathlib import Path
import json

root=Path("right-angle-20261208")
pages={"02":["J8","J9"],"03":["J5","J6","J7"]}
lcsc={"J5":"C46061677","J6":"C46061677","J7":"C46061677","J8":"C46061676","J9":"C46061676"}
project={}
for page,refs in pages.items():
    data=json.loads((root/f"换料前-原理图-{page}.json").read_text(encoding="utf-8-sig"))["result"]
    parts={c.get("designator"):c for c in data["components"] if c.get("designator")}
    deletes=set()
    connections=[]
    definitions=[]
    for ref in refs:
        original=parts[ref]
        local={str(p["pinNumber"]):p["net"] for p in original["pins"] if p["net"]}
        if ref=="J6":
            desired={"1":"GND","2":"BT_TX","3":"BT_TX_RAW","4":"V5_LOGIC"}
        else:
            desired=local
        for pin in original["pins"]:
            if not pin.get("net"):
                continue
            xy=(pin["x"],pin["y"])
            matched=[w for w in data["wires"] if xy in ((w["x0"],w["y0"]),(w["x1"],w["y1"]))]
            assert len(matched)==1 and (not matched[0].get("net") or matched[0]["net"]==pin["net"]), (ref,pin,matched)
            w=matched[0]
            deletes.add(w["primitiveId"])
            if (w["x0"], w["y0"])==xy:
                end=(w["x1"],w["y1"])
            else:
                end=(w["x0"],w["y0"])
            one_marker=[m for m in data["pagePrimitives"]["components"]
                         if (m.get("x"),m.get("y"))==end and m.get("componentType") in ("netflag","netport") and
                         (m.get("net") or m.get("name"))==pin["net"]]
            deletes.update(m["primitiveId"] for m in one_marker)
        connections.extend({"kind":"net_label","net":net,"pin":f"{ref}:{num}"} for num,net in desired.items())
        definitions.append({"ref":ref,"primitiveId":original["primitiveId"],"uniqueId":original["uniqueId"],"part":lcsc[ref],"pins":desired})
    (root/f"换料接线-{page}.json").write_text(json.dumps({"connections":connections},indent=2),encoding="utf-8")
    project[page]={"components":definitions,"detach":sorted(deletes)}
(root/"弯针换料计划.json").write_text(json.dumps(project,indent=2),encoding="utf-8")
for page,details in project.items():
    print(page, "old wire/marker IDs", details["detach"])
