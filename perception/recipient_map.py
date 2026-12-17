"""Self-contained HTML evidence from a completed C270 sweep."""

import math
from base64 import b64encode


def render(folder, m):
    markers, cards = [], []
    for tag, v in sorted(m["tags"].items()):
        a = math.radians(v["turn_deg"])
        x, y = (
            420 - 4.65 * v["range_cm"] * math.sin(a),
            365 - 4.65 * v["range_cm"] * math.cos(a),
        )
        image = b64encode((folder / v["image"]).read_bytes()).decode()
        label = f"{abs(v['turn_deg']):.0f}° {'left' if a > 0 else 'right'}"
        color = ["#46dbba", "#79baff", "#ffb45b", "#daacff"][int(tag)]
        markers.append(f'''<g fill="{color}"><path d="M420 365L{x} {y}" stroke="{color}" stroke-width="1.7" stroke-dasharray="5 5"/>
        <circle cx="{x}" cy="{y}" r="19"/><text x="{x}" y="{y + 6}" fill="#0a2330" font-weight="750">ID {tag}</text>
        <text x="{x}" y="{y + 40}">{v["range_cm"]:.0f} cm</text></g>''')
        cards.append(f"""<div><img alt="C270 observation of ID {tag}" src="data:image/jpeg;base64,{image}"><h3><i style="background:{color}"></i>ID {tag}</h3>
        <b>{v["range_cm"]:.0f} cm · {label}</b><br>{v["observations"]} frames · {v["views"]} views</div>""")
    grid = "".join(
        f'<circle cx="420" cy="365" r="{4.65 * r}" fill="none" stroke="#2c4853"/><text x="60" y="{370 - 4.65 * r}" fill="#98b2bb">{r} cm</text>'
        for r in [20, 40, 60]
    )
    (
        folder / "index.html"
    ).write_text(f"""<!DOCTYPE html><html lang="en"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Relay · Recipient map</title>
<style>*{{box-sizing:border-box}}body{{font:16px/1.5 system-ui;background:#eff4f3;color:#102f35;margin:0}}main{{margin:auto;max-width:1020px;padding:22px}}header{{display:flex;justify-content:space-between;align-items:center;gap:16px;flex-wrap:wrap}}small{{font-weight:700;letter-spacing:1.4px;color:#00786c}}h1{{font-size:32px;letter-spacing:-1px;margin:0}}svg{{background:#0c232f;border-radius:18px;margin:14px 0;width:100%;max-height:430px;text-anchor:middle;font:15px system-ui}}section{{display:grid;grid-template-columns:repeat(4,1fr);gap:12px}}section div{{border-radius:12px;background:white;overflow:hidden;padding:0 14px 14px;font-size:14px;color:#4d666e}}img{{width:calc(100% + 28px);margin-left:-14px;display:block}}h3{{margin:8px 0 2px;font-size:20px;color:#112f34}}i{{display:inline-block;width:12px;height:12px;border-radius:50%;margin-right:7px}}b{{color:#133f48}}footer{{margin-top:17px;color:#46636a;font-size:14px}}@media(max-width:740px){{section{{grid-template-columns:repeat(2,1fr)}}}}</style>
<main><header><div><small>RELAY &nbsp; / &nbsp; C270 FIELD SCAN</small><h1>Recipient map</h1></div><div><b>4 of 4 located</b><br>{m["clockwise_deg"]}° on encoders · {m["stops"]} stops</div></header>
<svg viewBox="0 0 840 420" aria-label="Map relative to the final robot heading">{grid}
<path d="M420 365V26" stroke="#6a8893" stroke-dasharray="3 5"/><text x="420" y="20" fill="#b9d9dd">Forward</text>
{"".join(markers)}
<circle cx="420" cy="365" r="24" fill="#244a56" stroke="white"/><path d="M420 345l-12 29 12-5 12 5z" fill="white"/>
<text x="420" y="410" fill="white">Robot at scan end</text></svg><section>{"".join(cards)}</section>
<footer>Estimated from 4 cm black squares and wheel odometry. Ranges start at the wheel axle. Bearings use the final heading with a {m["seam_adjustment_deg"]:+.1f}° correction at the start of the scan. Each photo shows the C270 view at detection. This is a saved map. Opening it sends no commands.</footer></main></html>""")
