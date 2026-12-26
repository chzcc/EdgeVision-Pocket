"""Render a private, self-contained P1-B report from a freshly audited run."""
import csv
from html import escape
import json
from pathlib import Path
import sys

from audit import SECOND, audit


def render(root):
    result = audit(root)
    if not result.get("tx_count") or not result["audit_ok"]:
        raise ValueError("Capture incomplete or invalid; review uart-summary.json first")
    with (root / "seconds.csv").open(newline="") as f:
        windows = [[int(r["tx_count"]), int(r["rx_count"]), 0, 0, 0] for r in csv.DictReader(f)]
    previous = None
    worst = (0, 0)
    context = []
    with (root / "tx.csv").open(newline="") as f:
        for row in csv.DictReader(f):
            due, before, done = (int(row[k]) for k in ("due_ns", "before_ns", "tx_end_ns"))
            sec = (done - result["start_ns"]) // SECOND
            gap = done - previous if previous is not None else 0
            previous = done
            seq = int(row["seq"])
            context.append((seq, sec, gap, before-due, done-before, int(row["expirations"])))
            if gap > worst[0]:
                worst = (gap, seq)
            if 0 <= sec < len(windows):
                values = windows[sec]
                values[2] = max(values[2], gap)
                values[3] = max(values[3], before-due)
                values[4] += int(row["expirations"]) - 1
    sample = context[max(0,worst[1]-5):worst[1]+6]
    with (root/"worst-window.csv").open("w",newline="") as f:
        w = csv.writer(f)
        w.writerow(["seq","second","gap_ns","lateness_ns","write_ns","expirations"])
        w.writerows(sample)
    summary = result["tx_gap_ns"]
    figures = [
        ("逐秒最低发送量", str(result["min_tx_per_second"]), "帧 / 秒"),
        ("有效回包比例", f'{result["rx_ratio"]*100:.4f}', "%"),
        ("发送间隔 P99", f'{summary["p99"]/1e6:.3f}', "ms"),
        ("超过 20 ms", str(result["long_gap_count"]), "次")
    ]
    cards = "".join(f"<article>{label}<strong>{value}</strong>{unit}</article>"
                    for label,value,unit in figures)
    rows = "".join(f'<tr class="{"peak" if seq==worst[1] else ""}"><td>{seq}</td>'
                   f'<td>{sec}</td><td>{gap/1e6:.6f}</td><td>{late/1e6:.6f}</td>'
                   f'<td>{write/1e6:.6f}</td><td>{ticks}</td></tr>'
                   for seq,sec,gap,late,write,ticks in sample)
    initial = min(context[worst[1]][1],len(windows)-1)
    title = "X5 实机保持" if result["mode"]=="x5" else "伪终端模拟"
    page = TEMPLATE.replace("@DATA@", json.dumps(windows,separators=(",",":")))
    for key, value in {
        "LABEL": title, "CARDS": cards, "ROWS": rows, "SECONDS": len(windows),
        "MAX": len(windows)-1, "PEAK": initial, "RX": result["rx_count"],
        "TX": result["tx_count"], "RUN": escape(root.resolve().name),
        "DRAIN": result["rx_after_window"], "GAP": f'{worst[0]/1e6:.6f}',
    }.items():
        page = page.replace("@"+key+"@", str(value))
    (root/"timing.html").write_text(page,encoding="utf-8")


TEMPLATE = """<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>P1-B · 串口时序</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#f4f6f8;color:#132c40;font:16px/1.65 system-ui,sans-serif}
main{max-width:1050px;margin:auto;padding:32px 4%}header{color:#006958;font-weight:bold}
h1,h2,p{margin:8px 0 16px}h1{font-size:clamp(26px,5vw,38px)}h2{font-size:20px}
section,article{padding:20px;background:white;border:1px solid #d9e0e6;border-radius:12px}
section{margin-top:20px}.cards{display:grid;grid-template-columns:repeat(4,1fr);gap:12px}
strong{display:block;font-size:clamp(22px,3vw,32px);color:#006958;font-variant-numeric:tabular-nums}
article,p,footer{color:#485e70;font-size:14px}footer{margin:22px 0;overflow-wrap:anywhere}
canvas,input{display:block;width:100%}canvas{height:245px;cursor:crosshair}input{accent-color:#006958}
button{background:#005f51;color:white;border:0;border-radius:6px;padding:8px 16px;cursor:pointer;font:inherit}
output{display:block;margin:12px 0;font-variant-numeric:tabular-nums;min-height:50px}
.scroll{overflow-x:auto}table{border-collapse:collapse;width:100%;white-space:nowrap}
td,th{text-align:right;padding:7px 10px;border-bottom:1px solid #dde6ea;font:14px/1.5 monospace}
th{font-weight:bold}.peak{background:#ffedd1;color:#743509;font-weight:bold}
@media(max-width:650px){.cards{grid-template-columns:repeat(2,1fr)}section,article{padding:12px}}
</style><main><header>EDGEVISION POCKET　 /　 P1-B　 /　 @LABEL@</header>
<h1>UART1 通信周期 · @SECONDS@ 秒</h1>
<p>完整写入 @TX@ 帧，收到 @RX@ 帧有效回包，其中 @DRAIN@ 帧在统计窗口结束后收到。协议不含序号，未估算逐笔往返延迟。</p>
<div class="cards">@CARDS@</div><section>
<h2>每秒最大发送间隔</h2>
<p>横轴为秒，纵轴为毫秒。按本次写完时刻归入对应秒。橙色虚线为 20 ms。</p>
<canvas aria-label="每秒最大发送间隔，下方滑块可逐秒读取数据"></canvas>
<input type="range" aria-label="选择秒序号" min="0" max="@MAX@" value="@PEAK@">
<output aria-live="polite"></output><button type="button">定位最长间隔</button>
</section><section><h2>最长间隔 @GAP@ ms 附近的请求</h2>
<p>调度迟到取首次准备写入时刻减计划时刻。写入耗时包括短写后的等待，不包含串口线缆传输或电机响应。</p>
<div class="scroll"><table><thead><tr><th>请求号</th><th>秒序号</th><th>间隔 ms</th><th>调度迟到 ms</th><th>写入 ms</th><th>到期次数</th></tr></thead>
<tbody>@ROWS@</tbody></table></div></section><footer>本地实验记录 · @RUN@</footer></main>
<script>
const data=@DATA@, canvas=document.querySelector("canvas"), input=document.querySelector("input");
const ctx=canvas.getContext("2d"), label=document.querySelector("output");
function draw(){
 const i=Number(input.value), w=canvas.clientWidth, d=window.devicePixelRatio||1;
 canvas.width=w*d;canvas.height=245*d;ctx.scale(d,d);ctx.font="12px sans-serif";
 const top=Math.max(25,Math.ceil(Math.max(...data.map(x=>x[2]))/5000000)*5);
 const x=n=>36+n*(w-58)/Math.max(1,data.length-1),y=ms=>211-ms*190/top;
 for(let j=0;j<=top;j+=5){ctx.fillStyle="#415c70";ctx.fillText(j,5,y(j)+4);
 ctx.strokeStyle=j===20?"#ba570d":"#e6ebee";ctx.setLineDash(j===20?[4,4]:[]);
 ctx.beginPath();ctx.moveTo(36,y(j));ctx.lineTo(w-22,y(j));ctx.stroke()}
 ctx.setLineDash([]);ctx.strokeStyle="#007362";ctx.beginPath();
 data.forEach((r,n)=>ctx.lineTo(x(n),y(r[2]/1e6)));ctx.stroke();
 ctx.strokeStyle="#1c3551";ctx.beginPath();ctx.moveTo(x(i),18);ctx.lineTo(x(i),211);ctx.stroke();
 ctx.fillStyle="#1c3551";ctx.beginPath();ctx.arc(x(i),y(data[i][2]/1e6),4,0,Math.PI*2);ctx.fill();
 for(let j=0;j<=4;j++){let n=Math.round(j*(data.length-1)/4);ctx.fillText(n,x(n)-5,231)}
 const [tx,rx,gap,late,miss]=data[i];
 label.textContent="第 "+i+" 秒 ["+i+", "+(i+1)+")　发送 "+tx+"　接收 "+rx+
 "　最大间隔 "+(gap/1e6).toFixed(3)+" ms　最大调度迟到 "+(late/1e6).toFixed(3)+" ms　跳过 "+miss+" 个周期";
}
input.oninput=draw;window.onresize=draw;canvas.onclick=e=>{input.value=Math.round((e.offsetX-36)/(canvas.clientWidth-58)*(data.length-1));draw()};
document.querySelector("button").onclick=()=>{input.value=@PEAK@;draw()};draw();
</script></html>"""


if __name__=="__main__":
    render(Path(sys.argv[1]))
