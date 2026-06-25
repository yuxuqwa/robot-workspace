#!/usr/bin/env python3
"""
从 dds_monitor 导出的 CSV 读取 slot0-slot12 与 IMU 曲线并生成网页图。
- slot 图: 位置对比(state_q/cmd_q)、角速度对比(state_dq/cmd_dq)、力矩(state_tau_est)
- IMU 图: 欧拉角(roll/pitch/yaw)、重力投影(acc_x/acc_y/acc_z)
- 横轴: 时间统一为秒，并减去首帧得到「相对首帧时间」(s)，图中标注单位。
仅使用 Python 标准库。
"""

import argparse
import csv
import json
import os
import threading
import webbrowser
from http.server import ThreadingHTTPServer, SimpleHTTPRequestHandler

SLOTS = list(range(13))


def _safe_float(text, default=0.0):
    try:
        if text is None:
            return default
        s = str(text).strip()
        if s == "":
            return default
        return float(s)
    except (TypeError, ValueError):
        return default


def _read_monitor_csv(csv_path):
    with open(csv_path, "r", encoding="utf-8-sig", newline="") as f:
        rows = list(csv.reader(f))
    if len(rows) < 3:
        raise ValueError("CSV 行数不足，至少需要两行表头和一行数据")

    header_group = rows[0]
    header_field = rows[1]
    data_rows = rows[2:]
    if len(header_group) != len(header_field):
        raise ValueError("CSV 两行表头列数不一致")

    index_map = {}
    for i, (g, fld) in enumerate(zip(header_group, header_field)):
        key = (g.strip(), fld.strip())
        if key not in index_map:
            index_map[key] = i

    ts_idx = None
    ts_mode = None  # "raw_0p01ms" | "timestamp_local"
    k = ("lowstate_timestamp_raw_0p01ms", "lowstate_timestamp_raw_0p01ms")
    if k in index_map:
        ts_idx = index_map[k]
        ts_mode = "raw_0p01ms"
    if ts_idx is None:
        k2 = ("timestamp_local", "timestamp_local")
        if k2 in index_map:
            ts_idx = index_map[k2]
            ts_mode = "timestamp_local"
    if ts_idx is None:
        raise ValueError("找不到时间戳列（lowstate_timestamp_raw_0p01ms 或 timestamp_local）")

    slot_col = {}
    for s in SLOTS:
        g = "slot%d" % s
        state_q_idx = index_map.get((g, "state_q"))
        cmd_q_idx = index_map.get((g, "cmd_q"))
        state_dq_idx = index_map.get((g, "state_dq"))
        cmd_dq_idx = index_map.get((g, "cmd_dq"))
        tau_idx = index_map.get((g, "state_tau_est"))
        if state_q_idx is None or cmd_q_idx is None or state_dq_idx is None or cmd_dq_idx is None or tau_idx is None:
            raise ValueError("缺少 slot%d 的 state_q/cmd_q/state_dq/cmd_dq/state_tau_est 列" % s)
        slot_col[s] = (state_q_idx, cmd_q_idx, state_dq_idx, cmd_dq_idx, tau_idx)

    imu_rpy_r_idx = index_map.get(("imu", "imu_rpy_r"))
    imu_rpy_p_idx = index_map.get(("imu", "imu_rpy_p"))
    imu_rpy_y_idx = index_map.get(("imu", "imu_rpy_y"))
    imu_acc_x_idx = index_map.get(("imu", "imu_acc_x"))
    imu_acc_y_idx = index_map.get(("imu", "imu_acc_y"))
    imu_acc_z_idx = index_map.get(("imu", "imu_acc_z"))
    if (
        imu_rpy_r_idx is None
        or imu_rpy_p_idx is None
        or imu_rpy_y_idx is None
        or imu_acc_x_idx is None
        or imu_acc_y_idx is None
        or imu_acc_z_idx is None
    ):
        raise ValueError("缺少 IMU 列：imu_rpy_r/p/y 或 imu_acc_x/y/z")

    ts = []
    series = {}
    for s in SLOTS:
        series["slot%d_state_q" % s] = []
        series["slot%d_cmd_q" % s] = []
        series["slot%d_state_dq" % s] = []
        series["slot%d_cmd_dq" % s] = []
        series["slot%d_tau" % s] = []
    series["imu_rpy_r"] = []
    series["imu_rpy_p"] = []
    series["imu_rpy_y"] = []
    series["imu_gproj_x"] = []
    series["imu_gproj_y"] = []
    series["imu_gproj_z"] = []

    def _row_time_seconds(t_tick):
        """统一为绝对时间（秒）。raw：计数单位为 0.01ms；local：大整数按 Unix ms 处理。"""
        if ts_mode == "raw_0p01ms":
            return t_tick * 1e-5  # 0.01ms -> s
        if ts_mode == "timestamp_local":
            # 常见：Unix 毫秒 ~1.7e12；误当秒则 < 1e10
            if t_tick > 1e11:
                return t_tick * 1e-3
            return t_tick
        return t_tick * 1e-5

    for row in data_rows:
        t_tick = _safe_float(row[ts_idx] if ts_idx < len(row) else 0.0)
        ts.append(_row_time_seconds(t_tick))
        for s in SLOTS:
            state_q_idx, cmd_q_idx, state_dq_idx, cmd_dq_idx, tau_idx = slot_col[s]
            series["slot%d_state_q" % s].append(_safe_float(row[state_q_idx] if state_q_idx < len(row) else 0.0))
            series["slot%d_cmd_q" % s].append(_safe_float(row[cmd_q_idx] if cmd_q_idx < len(row) else 0.0))
            series["slot%d_state_dq" % s].append(_safe_float(row[state_dq_idx] if state_dq_idx < len(row) else 0.0))
            series["slot%d_cmd_dq" % s].append(_safe_float(row[cmd_dq_idx] if cmd_dq_idx < len(row) else 0.0))
            series["slot%d_tau" % s].append(_safe_float(row[tau_idx] if tau_idx < len(row) else 0.0))
        series["imu_rpy_r"].append(_safe_float(row[imu_rpy_r_idx] if imu_rpy_r_idx < len(row) else 0.0))
        series["imu_rpy_p"].append(_safe_float(row[imu_rpy_p_idx] if imu_rpy_p_idx < len(row) else 0.0))
        series["imu_rpy_y"].append(_safe_float(row[imu_rpy_y_idx] if imu_rpy_y_idx < len(row) else 0.0))
        # 重力投影曲线使用 IMU 加速度三轴
        series["imu_gproj_x"].append(_safe_float(row[imu_acc_x_idx] if imu_acc_x_idx < len(row) else 0.0))
        series["imu_gproj_y"].append(_safe_float(row[imu_acc_y_idx] if imu_acc_y_idx < len(row) else 0.0))
        series["imu_gproj_z"].append(_safe_float(row[imu_acc_z_idx] if imu_acc_z_idx < len(row) else 0.0))

    # 横轴：相对首帧的经过时间（秒），避免绝对时间戳数字过大
    if ts:
        t0 = ts[0]
        ts = [t - t0 for t in ts]
    return ts, series


def _build_html(ts, series, title):
    payload = {
        "ts": ts,
        # 横轴为相对首帧的经过时间（秒），见 _read_monitor_csv
        "xAxisLabel": "相对首帧时间",
        "xAxisUnit": "s",
    }
    payload.update(series)
    data_js = json.dumps(payload, ensure_ascii=False)

    rows = []
    for s in SLOTS:
        rows.append(
            """
  <div class="slot-row">
    <div class="chart-card">
      <h3>slot{0} 位置对比（state_q vs cmd_q）</h3>
      <div class="legend" id="leg_pos_{0}"></div>
      <svg id="svg_pos_{0}" width="640" height="260"></svg>
    </div>
    <div class="chart-card">
      <h3>slot{0} 力矩输出（state_tau_est）</h3>
      <div class="legend" id="leg_tau_{0}"></div>
      <svg id="svg_tau_{0}" width="640" height="260"></svg>
    </div>
  </div>
  <div class="slot-row">
    <div class="chart-card chart-wide">
      <h3>slot{0} 角速度对比（state_dq vs cmd_dq）</h3>
      <div class="legend" id="leg_dq_{0}"></div>
      <svg id="svg_dq_{0}" width="640" height="260"></svg>
    </div>
  </div>""".format(s)
        )

    rows.append(
        """
  <div class="slot-row">
    <div class="chart-card">
      <h3>IMU 欧拉角（roll / pitch / yaw）</h3>
      <div class="legend" id="leg_imu_rpy"></div>
      <svg id="svg_imu_rpy" width="640" height="260"></svg>
    </div>
    <div class="chart-card">
      <h3>IMU 重力投影（x / y / z）</h3>
      <div class="legend" id="leg_imu_gproj"></div>
      <svg id="svg_imu_gproj" width="640" height="260"></svg>
    </div>
  </div>"""
    )

    return """<!DOCTYPE html>
<html lang="zh">
<head>
<meta charset="UTF-8"/>
<title>{title}</title>
<style>
body {{ font-family: sans-serif; margin: 12px; background: #f5f5f5; color: #222; }}
h1 {{ font-size: 18px; margin: 0 0 12px; }}
.slot-row {{ display: grid; grid-template-columns: 1fr 1fr; gap: 14px; margin-bottom: 14px; }}
.chart-card {{ background:#fff; border-radius:8px; padding:10px; box-shadow:0 1px 3px rgba(0,0,0,0.1); }}
.chart-wide {{ grid-column: 1 / span 2; }}
h3 {{ margin:4px 0 8px; font-size:14px; }}
.legend {{ margin-bottom:6px; font-size:12px; display:flex; gap:8px; flex-wrap:wrap; }}
.leg-item {{ display:inline-flex; align-items:center; gap:6px; padding:2px 8px; border-radius:4px; background:#f7f7f7; }}
.leg-color {{ width:16px; height:4px; border-radius:2px; }}
.leg-name {{ cursor:pointer; user-select:none; }}
.leg-item.hide .leg-name {{ opacity:0.45; text-decoration:line-through; }}
.leg-item input[type="color"] {{ width:24px; height:20px; padding:0; border:1px solid #ccc; }}
.leg-item input[type="number"] {{ width:48px; height:20px; padding:0 4px; border:1px solid #ccc; font-size:11px; }}
#tip {{ position:fixed; background:rgba(0,0,0,0.85); color:#fff; padding:6px 10px; border-radius:4px; font-size:12px; pointer-events:none; display:none; z-index:9; }}
svg {{ display:block; cursor:crosshair; }}
</style>
</head>
<body>
<h1>{title}</h1>
<div id="tip"></div>
{rows_html}
<script>
var data = {data_js};
var W = 640, H = 260, M = {{ left: 56, right: 20, top: 20, bottom: 46 }};
var plotW = W - M.left - M.right, plotH = H - M.top - M.bottom;

function niceTicks(lo, hi, n) {{
  var span = hi - lo; if (span <= 0) return [lo];
  var step = span / (n || 6);
  var mag = Math.pow(10, Math.floor(Math.log(step) / Math.LN10));
  var norm = step / mag;
  if (norm <= 1) step = mag; else if (norm <= 2) step = 2 * mag; else if (norm <= 5) step = 5 * mag; else step = 10 * mag;
  var start = Math.ceil(lo / step) * step;
  var out = []; for (var v = start; v <= hi + step * 0.5; v += step) out.push(v);
  return out.length ? out : [lo];
}}

function fmt(v) {{
  var a = Math.abs(v);
  if (a >= 1000 || (a < 0.01 && v !== 0)) return v.toExponential(2);
  if (a >= 1) return v.toFixed(3);
  return v.toFixed(5);
}}

/** 横轴：相对时间（秒），避免与科学计数法混淆 */
function fmtX(v) {{
  var a = Math.abs(v);
  if (a >= 3600) return v.toFixed(2);
  if (a >= 60) return v.toFixed(3);
  if (a >= 1) return v.toFixed(4);
  if (a >= 0.01) return v.toFixed(5);
  return v.toFixed(6);
}}

function makeChart(svgId, legId, seriesList, colors) {{
  var svg = document.getElementById(svgId);
  var leg = document.getElementById(legId);
  if (!data.ts || data.ts.length === 0) return;
  var xBaseMin = data.ts[0], xBaseMax = data.ts[data.ts.length - 1];
  if (xBaseMax <= xBaseMin) xBaseMax = xBaseMin + 1e-9;
  var yMin = Infinity, yMax = -Infinity;
  for (var i = 0; i < seriesList.length; i++) {{
    var arr = data[seriesList[i].id];
    for (var j = 0; j < arr.length; j++) {{
      if (arr[j] < yMin) yMin = arr[j];
      if (arr[j] > yMax) yMax = arr[j];
    }}
  }}
  if (yMax <= yMin) yMax = yMin + 1;
  var yBaseMin = yMin, yBaseMax = yMax;
  var style = {{}};
  var visible = {{}};
  var view = {{ xMin: xBaseMin, xMax: xBaseMax, yMin: yBaseMin, yMax: yBaseMax }};
  for (var k = 0; k < seriesList.length; k++) {{
    style[seriesList[k].id] = {{ color: colors[k], width: 1.4 }};
    visible[seriesList[k].id] = true;
  }}

  function xScale(x) {{ return M.left + (x - view.xMin) / (view.xMax - view.xMin) * plotW; }}
  function yScale(y) {{ return M.top + plotH - (y - view.yMin) / (view.yMax - view.yMin) * plotH; }}
  function evtX(e) {{
    var r = svg.getBoundingClientRect();
    var w = r.width || 1;
    var x = (e.clientX - r.left) * (W / w);
    if (x < 0) x = 0; if (x > W) x = W;
    return x;
  }}
  function toDataX(px) {{ return view.xMin + (px - M.left) / plotW * (view.xMax - view.xMin); }}

  for (var a = 0; a < seriesList.length; a++) {{
    (function(s, color) {{
      var it = document.createElement("div");
      it.className = "leg-item";
      var c = document.createElement("span"); c.className = "leg-color"; c.style.background = color;
      var name = document.createElement("span"); name.className = "leg-name"; name.textContent = s.name;
      var pick = document.createElement("input"); pick.type = "color"; pick.value = color;
      var widthIn = document.createElement("input"); widthIn.type = "number"; widthIn.min = "0.5"; widthIn.max = "8"; widthIn.step = "0.1"; widthIn.value = String(style[s.id].width);
      it.appendChild(c); it.appendChild(name); it.appendChild(pick); it.appendChild(document.createTextNode("线宽")); it.appendChild(widthIn); leg.appendChild(it);
      name.addEventListener("click", function() {{
        visible[s.id] = !visible[s.id];
        it.classList.toggle("hide", !visible[s.id]);
        redraw();
      }});
      pick.addEventListener("input", function() {{
        style[s.id].color = this.value;
        c.style.background = this.value;
        redraw();
      }});
      widthIn.addEventListener("input", function() {{
        var w = parseFloat(this.value);
        if (!isFinite(w)) return;
        if (w < 0.5) w = 0.5;
        if (w > 8) w = 8;
        style[s.id].width = w;
        redraw();
      }});
    }})(seriesList[a], colors[a]);
  }}

  function redraw() {{
    var xTicks = niceTicks(view.xMin, view.xMax, 8);
    var yTicks = niceTicks(view.yMin, view.yMax, 6);
    var html = "";
    html += '<line x1="'+M.left+'" y1="'+M.top+'" x2="'+M.left+'" y2="'+(M.top+plotH)+'" stroke="#999"/>';
    html += '<line x1="'+M.left+'" y1="'+(M.top+plotH)+'" x2="'+(M.left+plotW)+'" y2="'+(M.top+plotH)+'" stroke="#999"/>';
    for (var i = 0; i < yTicks.length; i++) {{
      var y = yScale(yTicks[i]);
      html += '<line x1="'+(M.left-4)+'" y1="'+y+'" x2="'+M.left+'" y2="'+y+'" stroke="#999"/>';
      html += '<text x="'+(M.left-6)+'" y="'+(y+4)+'" text-anchor="end" font-size="11">'+fmt(yTicks[i])+'</text>';
    }}
    for (var j = 0; j < xTicks.length; j++) {{
      var x = xScale(xTicks[j]);
      html += '<line x1="'+x+'" y1="'+(M.top+plotH)+'" x2="'+x+'" y2="'+(M.top+plotH+4)+'" stroke="#999"/>';
      html += '<text x="'+x+'" y="'+(M.top+plotH+18)+'" text-anchor="middle" font-size="11">'+fmtX(xTicks[j])+'</text>';
    }}
    var xl = (data.xAxisLabel != null && data.xAxisLabel !== "") ? data.xAxisLabel : "相对首帧时间";
    var xu = (data.xAxisUnit != null && data.xAxisUnit !== "") ? data.xAxisUnit : "s";
    html += '<text x="'+(M.left+plotW/2)+'" y="'+(M.top+plotH+34)+'" text-anchor="middle" font-size="11" fill="#444">'+xl+' / '+xu+'</text>';
    for (var s = 0; s < seriesList.length; s++) {{
      var sid = seriesList[s].id;
      if (!visible[sid]) continue;
      var pts = [];
      var arr = data[sid];
      for (var p = 0; p < data.ts.length; p++) pts.push(xScale(data.ts[p]) + "," + yScale(arr[p]));
      html += '<polyline fill="none" stroke="'+style[sid].color+'" stroke-width="'+style[sid].width+'" points="'+pts.join(" ")+'"/>';
    }}
    svg.innerHTML = html;
  }}

  svg.addEventListener("mousemove", function(e) {{
    if (drag.on) {{
      var px = evtX(e);
      var dx = (px - drag.startX) / plotW * (drag.startXMax - drag.startXMin);
      view.xMin = drag.startXMin - dx;
      view.xMax = drag.startXMax - dx;
      view.yMin = yBaseMin;
      view.yMax = yBaseMax;
      redraw();
      return;
    }}
    var tip = document.getElementById("tip");
    var x = toDataX(evtX(e));
    var idx = 0;
    for (var i = 1; i < data.ts.length; i++) {{
      if (Math.abs(data.ts[i] - x) < Math.abs(data.ts[idx] - x)) idx = i;
    }}
    var parts = ["Δt=" + fmtX(data.ts[idx]) + " s"];
    for (var k = 0; k < seriesList.length; k++) {{
      var s = seriesList[k];
      parts.push(s.name + "=" + fmt(data[s.id][idx]));
    }}
    tip.textContent = parts.join("  ");
    tip.style.display = "block";
    tip.style.left = (e.clientX + 10) + "px";
    tip.style.top = (e.clientY + 8) + "px";
  }});
  var drag = {{ on: false, startX: 0, startXMin: 0, startXMax: 0 }};
  svg.addEventListener("mousedown", function(e) {{
    drag.on = true;
    drag.startX = evtX(e);
    drag.startXMin = view.xMin;
    drag.startXMax = view.xMax;
    svg.style.cursor = "grabbing";
  }});
  window.addEventListener("mouseup", function() {{
    drag.on = false;
    svg.style.cursor = "crosshair";
  }});
  svg.addEventListener("wheel", function(e) {{
    if (!e.ctrlKey) return;
    e.preventDefault();
    var px = evtX(e);
    var xCenter = toDataX(px);
    var k = e.deltaY > 0 ? 1.15 : (1.0 / 1.15);
    var xSpan = (view.xMax - view.xMin) * k;
    var xBaseSpan = xBaseMax - xBaseMin;
    if (xSpan < xBaseSpan * 1e-4) xSpan = xBaseSpan * 1e-4;
    if (xSpan > xBaseSpan * 1000) xSpan = xBaseSpan * 1000;
    var oldXSpan = view.xMax - view.xMin;
    view.xMin = xCenter - (xCenter - view.xMin) * (xSpan / oldXSpan);
    view.xMax = view.xMin + xSpan;
    view.yMin = yBaseMin;
    view.yMax = yBaseMax;
    redraw();
  }}, {{ passive: false }});
  svg.addEventListener("mouseleave", function() {{ document.getElementById("tip").style.display = "none"; }});
  redraw();
}}

""".format(
        title=title,
        rows_html="\n".join(rows),
        data_js=data_js,
    ) + "\n".join(
        [
            "makeChart('svg_pos_{0}', 'leg_pos_{0}', [{{id:'slot{0}_state_q',name:'state_q(rad)'}},{{id:'slot{0}_cmd_q',name:'cmd_q(rad)'}}], ['#1f77b4','#d62728']);".format(
                s
            )
            + "makeChart('svg_tau_{0}', 'leg_tau_{0}', [{{id:'slot{0}_tau',name:'tau_est(N*m)'}}], ['#2ca02c']);".format(s)
            + "makeChart('svg_dq_{0}', 'leg_dq_{0}', [{{id:'slot{0}_state_dq',name:'state_dq(rad/s)'}},{{id:'slot{0}_cmd_dq',name:'cmd_dq(rad/s)'}}], ['#9467bd','#ff7f0e']);".format(s)
            for s in SLOTS
        ]
    ) + """
makeChart('svg_imu_rpy', 'leg_imu_rpy', [
  {id:'imu_rpy_r',name:'roll(rad)'},
  {id:'imu_rpy_p',name:'pitch(rad)'},
  {id:'imu_rpy_y',name:'yaw(rad)'}
], ['#1f77b4','#d62728','#2ca02c']);
makeChart('svg_imu_gproj', 'leg_imu_gproj', [
  {id:'imu_gproj_x',name:'gproj_x(m/s^2)'},
  {id:'imu_gproj_y',name:'gproj_y(m/s^2)'},
  {id:'imu_gproj_z',name:'gproj_z(m/s^2)'}
], ['#9467bd','#8c564b','#e377c2']);
</script>
</body>
</html>
"""


def _write_html(html_path, content):
    with open(html_path, "w", encoding="utf-8", newline="") as f:
        f.write(content)


def _serve_directory(html_path, port):
    base_dir = os.path.abspath(os.path.dirname(html_path) or ".")
    filename = os.path.basename(html_path)
    os.chdir(base_dir)
    server = ThreadingHTTPServer(("127.0.0.1", port), SimpleHTTPRequestHandler)
    url = "http://127.0.0.1:%d/%s" % (port, filename)
    print("已启动本地网页: %s" % url)
    print("按 Ctrl+C 退出")
    timer = threading.Timer(0.5, lambda: webbrowser.open(url))
    timer.daemon = True
    timer.start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


def main():
    parser = argparse.ArgumentParser(
        description="读取 dds_monitor CSV，绘制 slot0-slot12 的位置/角速度/力矩曲线与 IMU 曲线网页"
    )
    parser.add_argument("--csv_path", help="monitor csv 文件路径")
    parser.add_argument("--out-html", default="", help="输出 html 路径，默认与 csv 同名")
    parser.add_argument("--serve", action="store_true", help="生成后启动本地网页服务")
    parser.add_argument("--port", type=int, default=8000, help="网页服务端口（默认 8000）")
    args = parser.parse_args()

    csv_path = os.path.abspath(args.csv_path)
    if not os.path.isfile(csv_path):
        raise FileNotFoundError("CSV 不存在: %s" % csv_path)
    out_html = os.path.abspath(args.out_html) if args.out_html else os.path.splitext(csv_path)[0] + "_slots.html"

    ts, series = _read_monitor_csv(csv_path)
    html = _build_html(ts, series, "DDS slot0-slot12 对比图")
    _write_html(out_html, html)
    print("已生成: %s" % out_html)

    if args.serve:
        _serve_directory(out_html, args.port)


if __name__ == "__main__":
    main()
