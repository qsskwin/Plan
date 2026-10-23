
  (() => {
    const root = document.getElementById('uav-initial-state-w10');
    const svg = root.querySelector('#uav-w10-svg');
    const modeInput = root.querySelector('#uav-w10-mode');
    const viewInput = root.querySelector('#uav-w10-view');
    const status = root.querySelector('#uav-w10-status');
    const ns = 'http://www.w3.org/2000/svg';
    const rad = Math.PI / 180;
    const phi = 20 * rad, theta = -15 * rad, psi = 30 * rad;
    const c = Math.cos, s = Math.sin;
    const add = (a,b) => a.map((v,i) => v+b[i]);
    const mul = (a,k) => a.map(v => v*k);
    const dot = (a,b) => a.reduce((v,x,i) => v+x*b[i],0);
    const norm = a => Math.hypot(...a);
    const mm = (a,b) => a.map(row => b[0].map((_,j) => row.reduce((v,x,k) => v+x*b[k][j],0)));
    const mv = (m,v) => m.map(row => dot(row,v));
    const rx = a => [[1,0,0],[0,c(a),-s(a)],[0,s(a),c(a)]];
    const ry = a => [[c(a),0,s(a)],[0,1,0],[-s(a),0,c(a)]];
    const rz = a => [[c(a),-s(a),0],[s(a),c(a),0],[0,0,1]];
    const R2 = mm(rz(psi),ry(theta));
    const R = mm(R2,rx(phi));
    const axes = [[1,0,0],[0,1,0],[0,0,1]];
    const body = axes.map(v => mv(R,v));
    const omegaB = [1,2,3], betaB = [-3,2,-0.5];
    const omegaN = mv(R,omegaB), betaN = mv(R,betaB);
    const series = n => `var(--viz-series-${n})`;
    const axisColors = [series(1),series(2),series(3)];
    const state = { mode:'all', azimuth:-135*rad, elevation:38*rad, view:'oblique' };
    const presets = { oblique:[-135,38], north:[0,6], east:[90,6], top:[-90,88] };
    const O = [0,0,0];
    let width=736, height=480, scale=80, labels=[], objects=[], drag=null;

    function el(name,attrs={},parent=svg) {
      const node = document.createElementNS(ns,name);
      Object.entries(attrs).forEach(([k,v]) => node.setAttribute(k,String(v)));
      parent.appendChild(node);
      return node;
    }
    function project(v) {
      const az=state.azimuth, e=state.elevation;
      const right=[s(az),-c(az),0];
      const up=[-s(e)*c(az),-s(e)*s(az),-c(e)];
      const forward=[-c(e)*c(az),-c(e)*s(az),s(e)];
      return [width/2+scale*dot(v,right),height/2-scale*dot(v,up),dot(v,forward)];
    }
    function path(points) {
      return points.map((v,i) => { const p=project(v); return `${i?'L':'M'}${p[0].toFixed(2)},${p[1].toFixed(2)}`; }).join(' ');
    }
    function line(points,color,stroke=1,dash='',opacity=1) {
      objects.push({depth:points.reduce((v,p)=>v+project(p)[2],0)/points.length,draw:() => el('path',{d:path(points),fill:'none',stroke:color,'stroke-width':stroke,'stroke-dasharray':dash,opacity,'stroke-linecap':'round','stroke-linejoin':'round'})});
    }
    function arrow(from,to,color,stroke=2,dash='',opacity=1) {
      line([from,to],color,stroke,dash,opacity);
      objects.push({depth:project(to)[2]-0.001,draw:() => {
        const p=project(from), q=project(to), dx=q[0]-p[0], dy=q[1]-p[1], len=Math.hypot(dx,dy);
        if(len<5) return;
        const ux=dx/len,uy=dy/len, h=stroke>2?10:7, w=stroke>2?4.5:3;
        el('polygon',{points:`${q[0]},${q[1]} ${q[0]-h*ux+w*uy},${q[1]-h*uy-w*ux} ${q[0]-h*ux-w*uy},${q[1]-h*uy+w*ux}`,fill:color,opacity});
      }});
    }
    function label(point,text,dx=10,dy=-12,priority=2,tooltip='') {
      labels.push({point,text,dx,dy,priority,tooltip});
    }
    function arc(transform,start,end,radius,color,text,tooltip) {
      const points=[];
      for(let i=0;i<=32;i++) points.push(mul(transform(start+(end-start)*i/32),radius));
      line(points,color,2);
      arrow(points[29],points[32],color,2);
      const a=points[0],b=points[32];
      line([mul(a,0.8),mul(a,1.15)],color,1);
      line([mul(b,0.8),mul(b,1.15)],color,1);
      label(mul(transform((start+end)/2),radius*1.06),text,8,-14,4,tooltip);
    }
    function polygon(points,fill,opacity=1) {
      objects.push({depth:points.reduce((v,p)=>v+project(p)[2],0)/points.length,draw:() => el('path',{d:path(points)+' Z',fill,'fill-opacity':opacity,stroke:'var(--muted-foreground)','stroke-width':1})});
    }
    function drawDrone() {
      const local = v => mv(R,v);
      const motors = [[0.43,0.43,0],[-0.43,0.43,0],[-0.43,-0.43,0],[0.43,-0.43,0]];
      line([local([-0.43,-0.43,0]),local([0.43,0.43,0])],'var(--muted-foreground)',7);
      line([local([-0.43,0.43,0]),local([0.43,-0.43,0])],'var(--muted-foreground)',7);
      motors.forEach(m => {
        const ring=[];
        for(let i=0;i<=48;i++) ring.push(local([m[0]+0.19*c(i/48*2*Math.PI),m[1]+0.19*s(i/48*2*Math.PI),-0.035]));
        polygon(ring,'var(--background)',0.9);
        line([local([m[0]-0.13,m[1],-0.035]),local([m[0]+0.13,m[1],-0.035])],'var(--muted-foreground)',2);
      });
      polygon([[0.26,0,0],[-0.15,-0.14,0],[-0.15,0.14,0]].map(local),'var(--muted-foreground)',0.35);
      line([local([0,0,-0.05]),local([0.28,0,-0.05])],axisColors[0],4);
    }
    function drawComponents(values,color,prefix,unit) {
      values.forEach((value,i) => {
        const tip=mul(body[i],value*0.5);
        arrow(O,tip,color,2,prefix==='β'?'5 4':'',0.85);
        label(tip,`${prefix}${['x','y','z'][i]} ${value>0?'+':''}${value}`,i===0?-12:10,i===1?17:-13,5,`${['xB','yB','zB'][i]} 轴分量：${value} ${unit}`);
      });
      const tips=values.map((v,i)=>mul(body[i],v*0.5));
      const total=tips.reduce(add,O);
      tips.forEach(tip=>line([tip,total],color,1,'2 5',0.3));
    }
    function drawLabels() {
      const used=[];
      labels.sort((a,b)=>b.priority-a.priority).forEach(item => {
        const p=project(item.point);
        const node=el('text',{class:'label','font-weight':item.priority>=5?'500':'400'});
        node.textContent=item.text;
        const box=node.getBBox(), bw=box.width, bh=Math.max(box.height,14);
        let best=null;
        const candidates=[[item.dx,item.dy],[12,-18],[12,22],[-bw-12,-18],[-bw-12,22],[-bw/2,-32],[-bw/2,38],[22,0],[-bw-22,0],[-bw/2,-52],[-bw/2,57]];
        for(const [dx,dy] of candidates) {
          const x=Math.max(7,Math.min(width-bw-7,p[0]+dx));
          const y=Math.max(bh+5,Math.min(height-9,p[1]+dy));
          const rect={x,y:y-bh+2,w:bw,h:bh};
          const overlaps=used.filter(b=>rect.x<b.x+b.w+5&&rect.x+rect.w+5>b.x&&rect.y<b.y+b.h+5&&rect.y+rect.h+5>b.y).length;
          const score=overlaps*100000+(x-(p[0]+item.dx))**2+(y-(p[1]+item.dy))**2;
          if(!best||score<best.score) best={x,y,rect,score};
          if(overlaps===0 && dx===item.dx&&dy===item.dy) break;
        }
        node.setAttribute('x',best.x);node.setAttribute('y',best.y);
        if(item.tooltip) node.setAttribute('data-tooltip',item.tooltip);
        used.push(best.rect);
        const nearestX=Math.max(best.x,Math.min(best.x+bw,p[0]));
        const nearestY=Math.max(best.y-bh+2,Math.min(best.y,p[1]));
        if(Math.hypot(nearestX-p[0],nearestY-p[1])>17) {
          const leader=el('path',{class:'leader',d:`M${p[0]},${p[1]} L${nearestX},${nearestY}`});
          svg.insertBefore(leader,node);
        }
      });
    }
    function draw() {
      width=Math.max(290,root.getBoundingClientRect().width);
      height=width<480?390:470;
      scale=Math.min((width-90)/3.7,(height-80)/3.3);
      svg.setAttribute('width',width);svg.setAttribute('height',height);svg.setAttribute('viewBox',`0 0 ${width} ${height}`);
      Array.from(svg.children).filter(n=>!['title','desc'].includes(n.localName)).forEach(n=>n.remove());
      labels=[];objects=[];
      const mode=state.mode;
      const showAngles=mode==='all'||mode==='attitude';
      const showOmega=mode==='all'||mode==='omega';
      const showBeta=mode==='all'||mode==='beta';
      axes.forEach((axis,i)=>{
        line([mul(axis,-0.8),O],'var(--border)',1,'3 5');
        const tip=mul(axis,1.95);
        arrow(O,tip,'var(--muted-foreground)',1);
        label(tip,['N · 北','E · 东','D · 下'][i],10,6,3);
      });
      body.forEach((axis,i)=>{
        const tip=mul(axis,1.55);
        arrow(O,tip,axisColors[i],2);
        label(tip,['xB · 前','yB · 右','zB · 下'][i],8,-8,6);
      });
      drawDrone();
      if(showAngles) {
        const x1=mv(rz(psi),axes[0]);
        const y1=mv(rz(psi),axes[1]);
        const z2=mv(R2,axes[2]);
        line([O,mul(x1,1.6)],'var(--muted-foreground)',1,'4 5',0.6);
        line([O,mul(y1,1.45)],'var(--muted-foreground)',1,'4 5',0.6);
        line([O,mul(z2,1.25)],'var(--muted-foreground)',1,'4 5',0.6);
        arc(a=>mv(rz(a),axes[0]),0,psi,1.7,axisColors[2],'ψ +30°','yaw：绕世界系正 zN，从 North 到机头的水平投影。');
        arc(a=>mv(mm(rz(psi),ry(a)),axes[0]),0,theta,1.23,axisColors[1],'θ −15°','pitch：绕偏航后的中间 y1 轴；负角使机头朝 Down 倾斜。');
        arc(a=>mv(mm(R2,rx(a)),axes[1]),0,phi,0.93,axisColors[0],'φ +20°','roll：绕机体正 xB 轴，从中间 y2 到最终机体 yB。');
        if(mode==='attitude') label(mul(y1,1.45),'y1 · pitch 轴',10,18,4);
      }
      if(showOmega) {
        const tip=mul(omegaN,0.5);
        arrow(O,tip,series(4),3.5);
        label(tip,'ω · 3.742 rad/s',10,17,8,'角速度合向量；机体系分量 [1, 2, 3] rad/s，按右手定则解释旋转。');
        if(mode==='omega') drawComponents(omegaB,series(4),'ω','rad/s');
      }
      if(showBeta) {
        const tip=mul(betaN,0.5);
        arrow(O,tip,series(5),3.5,'7 5');
        label(tip,'β · 3.640 rad/s²',10,-12,8,'角加速度合向量；机体系分量 [−3, 2, −0.5] rad/s²。');
        if(mode==='beta') drawComponents(betaB,series(5),'β','rad/s²');
      }
      objects.sort((a,b)=>b.depth-a.depth).forEach(o=>o.draw());
      const origin=project(O);el('circle',{cx:origin[0],cy:origin[1],r:3,fill:'var(--foreground)'});
      drawLabels();
      root.dataset.rendered='true';root.dataset.mode=mode;
      root.dataset.omegaNorm=norm(omegaB).toFixed(9);
      root.dataset.betaNorm=norm(betaB).toFixed(9);
    }
    function sync() { modeInput.value=state.mode;viewInput.value=state.view;draw(); }
    function applySaved(saved) {
      if(!saved||typeof saved!=='object') return;
      const m=saved.modelContent, p=saved.privateContent;
      if(m&&['all','attitude','omega','beta'].includes(m.mode)) state.mode=m.mode;
      if(p&&Number.isFinite(p.azimuth)&&Number.isFinite(p.elevation)) {
        state.azimuth=p.azimuth;state.elevation=Math.max(3*rad,Math.min(88*rad,p.elevation));
        state.view=Object.prototype.hasOwnProperty.call(presets,p.view)?p.view:'free';
      }
    }
    function save() {
      if(window.openai?.setWidgetState) window.openai.setWidgetState({
        modelContent:{mode:state.mode,instantTimeS:0,anglesDeg:[20,-15,30],omegaBodyRadps:omegaB,betaBodyRadps2:betaB},
        privateContent:{azimuth:state.azimuth,elevation:state.elevation,view:state.view}
      }).catch(()=>{});
    }
    modeInput.addEventListener('change',()=>{
      state.mode=modeInput.value;draw();save();
      status.textContent={all:'ZYX 姿态角 · 角速度合向量 · 角加速度合向量',attitude:'ψ：绕 zN；θ：绕中间 y1；φ：绕 xB',omega:'角速度：合向量与三个机体系分量 · rad/s',beta:'角加速度：合向量与三个机体系分量 · rad/s²'}[state.mode];
    });
    viewInput.addEventListener('change',()=>{
      const v=presets[viewInput.value];if(!v)return;
      state.view=viewInput.value;state.azimuth=v[0]*rad;state.elevation=v[1]*rad;draw();save();
    });
    svg.addEventListener('pointerdown',e=>{
      if(e.button!==0)return;drag={x:e.clientX,y:e.clientY,az:state.azimuth,el:state.elevation};
      svg.setPointerCapture(e.pointerId);svg.classList.add('dragging');
    });
    svg.addEventListener('pointermove',e=>{
      if(!drag)return;
      state.azimuth=drag.az-(e.clientX-drag.x)*0.008;
      state.elevation=Math.max(3*rad,Math.min(88*rad,drag.el+(e.clientY-drag.y)*0.008));
      state.view='free';viewInput.value='free';draw();
    });
    function finishDrag(){if(!drag)return;drag=null;svg.classList.remove('dragging');save();}
    svg.addEventListener('pointerup',finishDrag);svg.addEventListener('pointercancel',finishDrag);
    window.addEventListener('openai:set_globals',e=>{
      const saved=e.detail?.globals?.widgetState;if(saved){applySaved(saved);sync();}
    });
    applySaved(window.openai?.widgetState);
    new ResizeObserver(draw).observe(root);
    sync();
  })();
  