import re
from xml.sax.saxutils import escape
PAL = {
 'blue':   ('#dae8fc','#6c8ebf'),   # FPGA / RTL
 'orange': ('#ffe6cc','#d79b00'),   # analog
 'purple': ('#e1d5e7','#9673a6'),   # memory
 'red':    ('#f8cecc','#b85450'),   # power
 'green':  ('#d5e8d4','#82b366'),   # video
 'yellow': ('#fff2cc','#d6b656'),   # software / CPU
 'grey':   ('#f5f5f5','#666666'),   # verification / generic
 'teal':   ('#d0ecee','#2f8f9a'),   # clock / reset / CDC
 'white':  ('#ffffff','#666666'),   # external pins / plain
}
LOOP = '#cc0099'
def H(title=None, *lines):
    parts=[]
    if title: parts.append('<b>%s</b>'%escape(title))
    for l in lines: parts.append(escape(l))
    return '<br>'.join(parts)
def A(s): return escape(s, {'"':'&quot;'})
class Dia:
    def __init__(s, name, w, h, bg='#ffffff'):   # bg: page background (solid white by default)
        s.name=name; s.w=w; s.h=h; s.bg=bg; s.cells=[]; s.boxes={}; s.edges=[]; s.n=1
    def nid(s): s.n+=1; return 'c%d'%s.n
    def box(s, id, x,y,w,h, html, kind='blue', cont=False, fs=12, dashed=False, parent=None, align='center', va='middle', bold=False, shape='rounded', stroke=None, calign='left'):
        f,st = PAL[kind]
        if stroke: st=stroke
        style = 'rounded=%d;arcSize=%d;whiteSpace=wrap;html=1;fontSize=%d;strokeWidth=%s;'%(1 if shape=='rounded' else 0, 6 if not cont else 2, fs, '2' if cont else '1.5')
        if cont:
            style += 'fillColor=none;strokeColor=%s;dashed=1;dashPattern=6 4;verticalAlign=top;align=%s;spacingLeft=10;spacingRight=10;spacingTop=4;fontStyle=1;'%(st,calign)
        else:
            style += 'fillColor=%s;strokeColor=%s;align=%s;verticalAlign=%s;'%(f,st,align,va)
            if dashed: style += 'dashed=1;'
        s.boxes[id]=dict(x=x,y=y,w=w,h=h,cont=cont,html=html,fill=f,stroke=st,fs=fs,dashed=dashed,align=align,calign=calign)
        s.cells.append('<mxCell id="%s" value="%s" style="%s" vertex="1" parent="1"><mxGeometry x="%d" y="%d" width="%d" height="%d" as="geometry"/></mxCell>'%(id,A(html),style,x,y,w,h))
    def text(s, id, x,y,w,h, html, fs=12, align='left', color='#333333', bold=False):
        s.texts=getattr(s,'texts',[]); s.texts.append((x,y,w,h,html,fs,bold))
        style='text;html=1;whiteSpace=wrap;align=%s;verticalAlign=top;fontSize=%d;fontColor=%s;%s'%(align,fs,color,'fontStyle=1;' if bold else '')
        s.cells.append('<mxCell id="%s" value="%s" style="%s" vertex="1" parent="1"><mxGeometry x="%d" y="%d" width="%d" height="%d" as="geometry"/></mxCell>'%(id,A(html),style,x,y,w,h))
        s.texts=getattr(s,'texts',[]); 
    def P(s, id, side, f=0.5):
        b=s.boxes[id]
        if side=='l': return (b['x'], b['y']+b['h']*f)
        if side=='r': return (b['x']+b['w'], b['y']+b['h']*f)
        if side=='t': return (b['x']+b['w']*f, b['y'])
        if side=='b': return (b['x']+b['w']*f, b['y']+b['h'])
    def PA(s, id, side, a):   # absolute coordinate along the side
        b=s.boxes[id]
        if side in 'lr': return (b['x'] if side=='l' else b['x']+b['w'], a)
        return (a, b['y'] if side=='t' else b['y']+b['h'])
    def edge(s, src, p1, tgt, p2, label='', via=(), color='#333333', dashed=False, both=False, w=2, lab_dx=0, lab_dy=0, fs=11, lrel=0.0):
        """p1/p2 absolute boundary points (from P/PA)"""
        sb=s.boxes[src]; tb=s.boxes[tgt]
        def frac(b,p): return ((p[0]-b['x'])/b['w'], (p[1]-b['y'])/b['h'])
        ex,ey=frac(sb,p1); nx,ny=frac(tb,p2)
        style=('edgeStyle=orthogonalEdgeStyle;rounded=0;html=1;jettySize=auto;orthogonalLoop=1;strokeWidth=%s;strokeColor=%s;fontSize=%d;fontColor=#222222;labelBackgroundColor=#ffffff;'
               'endArrow=block;endFill=1;%s%sexitX=%.4f;exitY=%.4f;exitDx=0;exitDy=0;entryX=%.4f;entryY=%.4f;entryDx=0;entryDy=0;')%(w,color,fs,'startArrow=block;startFill=1;' if both else '', 'dashed=1;dashPattern=8 4;' if dashed else '', ex,ey,nx,ny)
        id=s.nid()
        pts=''.join('<mxPoint x="%d" y="%d"/>'%(x,y) for x,y in via)
        arr='<Array as="points">%s</Array>'%pts if via else ''
        s.cells.append('<mxCell id="%s" value="%s" style="%s" edge="1" parent="1" source="%s" target="%s"><mxGeometry relative="1" x="%s" as="geometry">%s</mxGeometry></mxCell>'%(id,A(label),style,src,tgt,lrel,arr))
        s.edges.append(dict(id=id,src=src,tgt=tgt,pts=[p1]+list(via)+[p2],label=label,lrel=lrel,color=color,dashed=dashed,both=both,w=w))
    def xml(s):
        out='<mxfile host="app.diagrams.net" agent="claude" version="24.0.0" type="device">\n  <diagram id="%s" name="%s">\n    <mxGraphModel dx="1400" dy="900" grid="1" gridSize="10" guides="1" tooltips="1" connect="1" arrows="1" fold="1" page="1" pageScale="1" pageWidth="%d" pageHeight="%d" background="%s" math="0" shadow="0">\n      <root>\n        <mxCell id="0"/>\n        <mxCell id="1" parent="0"/>\n'%(s.name,A(s.name),s.w,s.h,s.bg)
        out+=''.join('        '+c+'\n' for c in s.cells)
        out+='      </root>\n    </mxGraphModel>\n  </diagram>\n</mxfile>\n'
        return out
    def check(s):
        warn=[]
        ids=list(s.boxes)
        def contains(a,b):
            A_,B=s.boxes[a],s.boxes[b]
            return A_['x']<=B['x'] and A_['y']<=B['y'] and A_['x']+A_['w']>=B['x']+B['w'] and A_['y']+A_['h']>=B['y']+B['h']
        for i,a in enumerate(ids):
            for b in ids[i+1:]:
                A_,B=s.boxes[a],s.boxes[b]
                if contains(a,b) or contains(b,a): continue
                if A_['x']<B['x']+B['w'] and B['x']<A_['x']+A_['w'] and A_['y']<B['y']+B['h'] and B['y']<A_['y']+A_['h']:
                    warn.append('BOX OVERLAP %s %s'%(a,b))
        segs=[]
        for e in s.edges:
            pts=e['pts']
            for k in range(len(pts)-1):
                p,q=pts[k],pts[k+1]
                if p[0]!=q[0] and p[1]!=q[1]: warn.append('NONORTHO edge %s %s->%s seg %s-%s'%(e['id'],e['src'],e['tgt'],p,q))
                segs.append((e['id'],p,q,e))
                for bid,b in s.boxes.items():
                    if b['cont'] or bid in (e['src'],e['tgt']): continue
                    x0,x1=sorted((p[0],q[0])); y0,y1=sorted((p[1],q[1]))
                    if x1>b['x']+1 and x0<b['x']+b['w']-1 and y1>b['y']+1 and y0<b['y']+b['h']-1:
                        warn.append('EDGE %s (%s->%s) crosses box %s'%(e['id'],e['src'],e['tgt'],bid))
            # label position: middle of the path
            if e['label']:
                L=[abs(pts[k+1][0]-pts[k][0])+abs(pts[k+1][1]-pts[k][1]) for k in range(len(pts)-1)]
                half=sum(L)*(e['lrel']+1)/2; k=0
                while half>L[k]: half-=L[k]; k+=1
                p,q=pts[k],pts[k+1]; t=half/L[k] if L[k] else 0
                cx,cy=p[0]+(q[0]-p[0])*t, p[1]+(q[1]-p[1])*t
                lw=len(e['label'])*6.3+8; lh=18
                for bid,b in s.boxes.items():
                    if b['cont']: continue
                    if cx+lw/2>b['x'] and cx-lw/2<b['x']+b['w'] and cy+lh/2>b['y'] and cy-lh/2<b['y']+b['h']:
                        warn.append('LABEL "%s" of edge %s overlaps box %s'%(e['label'],e['id'],bid))
                e['lbl']=(cx,cy,lw,lh)
        # edge crossings
        for i in range(len(segs)):
            for j in range(i+1,len(segs)):
                ei,p1,q1,_=segs[i]; ej,p2,q2,_=segs[j]
                if ei==ej: continue
                h1=p1[1]==q1[1]; h2=p2[1]==q2[1]
                if h1==h2: 
                    # collinear overlap
                    if h1 and p1[1]==p2[1]:
                        a0,a1=sorted((p1[0],q1[0])); b0,b1=sorted((p2[0],q2[0]))
                        if min(a1,b1)-max(a0,b0)>1: warn.append('EDGE OVERLAP %s %s'%(ei,ej))
                    if (not h1) and p1[0]==p2[0]:
                        a0,a1=sorted((p1[1],q1[1])); b0,b1=sorted((p2[1],q2[1]))
                        if min(a1,b1)-max(a0,b0)>1: warn.append('EDGE OVERLAP %s %s'%(ei,ej))
                    continue
                if h1: (hx0,hx1),hy=sorted((p1[0],q1[0])),p1[1]; vx=p2[0]; (vy0,vy1)=sorted((p2[1],q2[1]))
                else: (hx0,hx1),hy=sorted((p2[0],q2[0])),p2[1]; vx=p1[0]; (vy0,vy1)=sorted((p1[1],q1[1]))
                if hx0<vx<hx1 and vy0<hy<vy1: warn.append('EDGE CROSS %s %s at (%s,%s)'%(ei,ej,vx,hy))
        # label vs edges of other edges (rough)
        for e in s.edges:
            if 'lbl' not in e: continue
            cx,cy,lw,lh=e['lbl']
            for (ej,p,q,_) in segs:
                if ej==e['id']: continue
                x0,x1=sorted((p[0],q[0])); y0,y1=sorted((p[1],q[1]))
                if x1>cx-lw/2 and x0<cx+lw/2 and y1>cy-lh/2 and y0<cy+lh/2:
                    warn.append('LABEL "%s" (%s) touches edge %s'%(e['label'],e['id'],ej))
        return warn
def save(d, path):
    import xml.dom.minidom
    x=d.xml(); xml.dom.minidom.parseString(x)
    import os
    here=os.path.dirname(os.path.abspath(__file__))
    path=os.path.join(here, path)              # outputs go next to the scripts (docs/diagrams/)
    open(path,'w').write(x)
    w=d.check()
    if os.environ.get('DIAG_SVG'):             # optional rough SVG preview: DIAG_SVG=1 python3 d1.py
        render(d, os.path.join(here, '%s.svg'%d.name))
    print(d.name, 'OK', len(d.boxes),'boxes',len(d.edges),'edges', len(w),'warnings')
    for k in w: print('  ',k)

def render(d, path):
    import re, html as H_
    o=['<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" font-family="Arial" ><rect width="100%%" height="100%%" fill="white"/>'%(d.w,d.h)]
    def lines(h):
        parts=re.split(r'<br>',h)
        return [H_.unescape(re.sub('<[^>]+>','',p)) for p in parts], [p.startswith('<b>') for p in parts]
    def wrap(t,maxc):
        out=[];cur=''
        for w in t.split(' '):
            if len(cur)+len(w)+1>maxc and cur: out.append(cur);cur=w
            else: cur=(cur+' '+w).strip()
        out.append(cur);return out
    for bid,b in d.boxes.items():
        o.append('<rect x="%s" y="%s" width="%s" height="%s" rx="6" fill="%s" stroke="%s" stroke-width="1.5" %s/>'%(b['x'],b['y'],b['w'],b['h'],'none' if b['cont'] else b['fill'],b['stroke'],'stroke-dasharray="6 4"' if (b['cont'] or b['dashed']) else ''))
        ls,bd=lines(b['html']); fs=b['fs']; cw=fs*0.55
        rows=[]
        for l,bb in zip(ls,bd):
            for w in wrap(l,max(5,int((b['w']-12)/cw))): rows.append((w,bb))
        if b['cont']:
            ty=b['y']+fs+6; anchor='end' if b['calign']=='right' else 'start'; tx=b['x']+b['w']-10 if anchor=='end' else b['x']+10
        else:
            ty=b['y']+b['h']/2-len(rows)*(fs+3)/2+fs; anchor='middle'; tx=b['x']+b['w']/2
        for w,bb in rows:
            o.append('<text x="%s" y="%s" font-size="%d" text-anchor="%s" %s>%s</text>'%(tx,ty,fs,anchor,'font-weight="bold"' if (bb or b['cont']) else '',H_.escape(w)))
            ty+=fs+3
    for (x,y,w,h,html,fs,bd) in getattr(d,'texts',[]):
        ls,_=lines(html); ty=y+fs
        for l in ls:
            for w_ in wrap(l,int(w/(fs*0.55))):
                o.append('<text x="%s" y="%s" font-size="%d" %s>%s</text>'%(x,ty,fs,'font-weight="bold"' if bd else '',H_.escape(w_))); ty+=fs+3
    for e in d.edges:
        pts=' '.join('%s,%s'%p for p in e['pts'])
        o.append('<polyline points="%s" fill="none" stroke="%s" stroke-width="%s" %s marker-end="url(#a)"/>'%(pts,e['color'],e['w'],'stroke-dasharray="8 4"' if e['dashed'] else ''))
        if e['label'] and 'lbl' in e:
            cx,cy,lw,lh=e['lbl']
            o.append('<rect x="%s" y="%s" width="%s" height="%s" fill="white" opacity="0.9"/><text x="%s" y="%s" font-size="11" text-anchor="middle">%s</text>'%(cx-lw/2,cy-lh/2,lw,lh,cx,cy+4,H_.escape(e['label'])))
    o.insert(1,'<defs><marker id="a" markerWidth="8" markerHeight="8" refX="7" refY="4" orient="auto"><path d="M0,0 L8,4 L0,8 z" fill="#333"/></marker></defs>')
    o.append('</svg>')
    open(path,'w').write('\n'.join(o))
