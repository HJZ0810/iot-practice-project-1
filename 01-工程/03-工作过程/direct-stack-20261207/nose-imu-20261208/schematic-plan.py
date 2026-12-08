from pathlib import Path
import json

root=Path("nose-imu-20261208")
replacements={
 "01":{"C1":"C2173106","C2":"C2173106"},
 "02":{"C3":"C342603","R1":"C351872","R2":"C351872"},
 "03":{"U3":"C2652110","C5":"C2173106","J6":"C46061678","J7":"C46635844"},
}
rename={"BT_TX":"UART_AUX_TX","BT_RX":"UART_AUX_RX","BT_TX_RAW":"UART_AUX_RX_IN"}
override={"J6":{"1":"GND","2":"UART_AUX_TX","3":"UART_AUX_RX_IN","4":"V5_LOGIC","5":"DRV3V3_AUX"},
          "J7":{"1":"V3V3","2":"GND","3":"I2C_SCL","4":"I2C_SDA","7":"GND"}}
plan={}
for page, changes in replacements.items():
    data=json.loads((root/f"改版前-原理图-{page}.json").read_text(encoding="utf-8-sig"))["result"]
    parts={p["designator"]:p for p in data["components"] if p.get("designator")}
    collection=set()
    definitions=[]
    updated_pins={}
    program=[]
    for ref,part in parts.items():
        selected=[p for p in part["pins"] if p.get("net") and (ref in changes or p["net"] in rename)]
        if not selected:
            continue
        desired=override.get(ref,{p["pinNumber"]:rename.get(p["net"],p["net"]) for p in selected})
        for pin in selected:
            loc=(pin["x"],pin["y"])
            candidates=[w for w in data["wires"] if loc in ((w["x0"],w["y0"]),(w["x1"],w["y1"]))]
            assert len(candidates)==1 and (not candidates[0].get("net") or candidates[0]["net"]==pin["net"]), (page,ref,pin,candidates)
            w=candidates[0]
            collection.add(w["primitiveId"])
            a,b=(w["x0"],w["y0"]),(w["x1"],w["y1"])
            far=b if a==loc else a
            touching=[(q["designator"],p["pinNumber"]) for q in parts.values() for p in q["pins"] if (p["x"],p["y"])==far]
            assert not touching, (ref,pin,touching)
            other=[v for v in data["wires"] if v["primitiveId"]!=w["primitiveId"]
                   and far in ((v["x0"],v["y0"]),(v["x1"],v["y1"]))]
            assert not other, (ref,pin,other)
            markers=[m for m in data["pagePrimitives"]["components"] if (m.get("x"),m.get("y"))==far
                     and m.get("componentType") in ("netflag","netport") and (m.get("net") or m.get("name"))==pin["net"]]
            collection.update(m["primitiveId"] for m in markers)
        updated_pins[ref]=desired
        program.extend({"pin":f"{ref}:{n}","net":net,"kind":"net_label"} for n,net in desired.items())
        if ref in changes:
            nc=["5","6","8"] if ref=="J7" else [str(p["pinNumber"]) for p in part["pins"] if p.get("noConnected")]
            definitions.append({"ref":ref,"id":part["primitiveId"],"unique":part["uniqueId"],"lcsc":changes[ref],"nc":nc})
    plan[page]={"parts":definitions,"remove":sorted(collection),"pins":updated_pins}
    (root/f"原理接线规格-{page}.json").write_text(json.dumps({"connections":program},indent=2),encoding="utf-8")
    print(page,len(definitions),"devices,",len(collection),"isolated old stubs and markers,",len(program),"new pin nets")
(root/"原理写入计划.json").write_text(json.dumps(plan,indent=2),encoding="utf-8")

