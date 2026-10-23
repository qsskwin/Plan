"""在独立离屏页面核对本次图形；不连接用户的浏览器或 C++ 程序。"""
import json
import os
import sys
from pathlib import Path

os.environ['QT_QPA_PLATFORM'] = 'offscreen'
from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtWidgets import QApplication
from PyQt5.QtWebEngineWidgets import QWebEngineView

QApplication.setAttribute(Qt.AA_UseSoftwareOpenGL)
app = QApplication(sys.argv)
folder = Path(__file__).resolve().parent
fragment = folder.parent.joinpath('initial-uav-attitude.html').read_text(encoding='utf-8')
palette = """
:root {--background:#ffffff;--foreground:#1b2026;--muted-foreground:#626b78;
--border:#d5d9de;--viz-series-1:#276bd1;--viz-series-2:#b97312;
--viz-series-3:#22825b;--viz-series-4:#8054c5;--viz-series-5:#c84457;
--primary:#e1e5eb;--primary-foreground:#1b2026;--popover:#ffffff;--popover-foreground:#1b2026;}
body { margin:0; font:14px 'Microsoft YaHei',sans-serif; color:var(--foreground); background:var(--background); }
h3 {font-size:16px;font-weight:500;margin:0 0 12px;}
select {font:inherit;max-width:100%;color:var(--foreground);background:var(--background);}
.viz-controls {display:flex;gap:12px;flex-wrap:wrap;margin-top:12px;}
.form-label {display:flex;gap:5px;align-items:center;}
.text-small {font-size:12px;}
.table-responsive {overflow-x:auto;}
.table {border-collapse:collapse;width:100%;}
.table th,.table td {padding:6px 4px;text-align:left;border-bottom:1px solid var(--border);font-weight:400;white-space:nowrap;}
"""
page_html = '<!doctype html><html><head><meta charset="utf-8"><style>' + palette + '</style></head><body>' + fragment + '</body></html>'
view = QWebEngineView()
view.resize(736, 850)
view.show()
results = []
steps = [('all',736,850,'oblique'),('attitude',736,850,'oblique'),('omega',736,850,'oblique'),('beta',736,850,'oblique'),('all',360,1000,'oblique'),('attitude',360,1000,'top'),('omega',736,850,'north'),('beta',736,850,'east'),('all',320,1000,'oblique'),('beta',320,1000,'oblique')]

def capture():
    if not steps:
        folder.joinpath('visual_checks.json').write_text(json.dumps(results,ensure_ascii=False,indent=2),encoding='utf-8')
        print(json.dumps(results,ensure_ascii=False))
        app.quit()
        return
    mode, width, height, camera = steps.pop(0)
    view.resize(width,height)
    code = """(() => {
      const input=document.getElementById('uav-w10-mode');
      input.value=%s; input.dispatchEvent(new Event('change'));
      const camera=document.getElementById('uav-w10-view');
      camera.value=%s;camera.dispatchEvent(new Event('change'));
      const svg=document.getElementById('uav-w10-svg');
      const labels=[...svg.querySelectorAll('text')].map(t=>({text:t.textContent,box:{x:t.getBBox().x,y:t.getBBox().y,width:t.getBBox().width,height:t.getBBox().height}}));
      let overlaps=0;
      for(let i=0;i<labels.length;i++) for(let j=i+1;j<labels.length;j++) {
        const a=labels[i].box,b=labels[j].box;
        if(a.x<b.x+b.width&&a.x+a.width>b.x&&a.y<b.y+b.height&&a.y+a.height>b.y) overlaps++;
      }
      return {rendered:document.getElementById('uav-initial-state-w10').dataset.rendered,
      mode:document.getElementById('uav-initial-state-w10').dataset.mode,
      svgWidth:svg.getAttribute('width'),svgHeight:svg.getAttribute('height'),labels:labels.length,overlaps,
      finite:![...svg.querySelectorAll('path')].some(p=>/NaN|Infinity/.test(p.getAttribute('d'))),
      omegaNorm:document.getElementById('uav-initial-state-w10').dataset.omegaNorm,
      betaNorm:document.getElementById('uav-initial-state-w10').dataset.betaNorm,
      horizontalOverflow:document.documentElement.scrollWidth>window.innerWidth};
    })()""" % (json.dumps(mode),json.dumps(camera))
    def checked(value):
        if not value or value.get('rendered') != 'true' or not value.get('finite') or value.get('overlaps'):
            print('FAILED',mode,width,value)
            folder.joinpath('failed_check.json').write_text(json.dumps(value,ensure_ascii=False,indent=2),encoding='utf-8')
        results.append(dict(value or {}, requestedWidth=width,camera=camera))
        def save_image():
            view.grab().save(str(folder / f'{mode}-{width}-{camera}.png'))
            capture()
        QTimer.singleShot(60,save_image)
    QTimer.singleShot(60,lambda:view.page().runJavaScript(code,checked))

view.loadFinished.connect(lambda ok: QTimer.singleShot(150,capture) if ok else app.quit())
view.setHtml(page_html)
QTimer.singleShot(20000,lambda:(print('TIMEOUT'),app.quit()))
app.exec_()
