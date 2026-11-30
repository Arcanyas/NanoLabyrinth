"""Continuous micromouse simulation. Run with --test for headless checks."""
import math,sys,argparse,heapq
from collections import deque
from config import Config
from physics import Pose,Body,wrap,clip,scan,footprint,raycast
from baseline_v01 import Maze,neighbor,inside,edge,N
START=(0,7)
def angle(h):return wrap((h-1)*math.pi/2)
def center(cell,c):return ((cell[0]+.5)*c.pitch,(cell[1]+.5)*c.pitch)
class World:
    def __init__(self,seed,c):
        self.maze=Maze(seed);self.rects=[];self.segments=[];self.c=c
        for x in range(N):
            for y in range(N):
                for h in (0,1,2,3):
                    cell=(x,y);n=neighbor(cell,h)
                    if inside(n) and h in (0,3):continue
                    if not self.maze.wall(cell,h):continue
                    p=c.pitch;a=x*p;b=y*p
                    seg=[(a,b,a+p,b),(a+p,b,a+p,b+p),(a,b+p,a+p,b+p),(a,b,a,b+p)][h]
                    self.segments.append((cell,h,seg));x0,y0,x1,y1=seg;t=c.wall/2
                    self.rects.append((x0-t,y0-t,x1+t,y1+t))
    def goal_sensor(self,p):return (int(p.x/self.c.pitch),int(p.y/self.c.pitch)) in self.maze.goal
class Navigation:
    """Planner sees only observations and ideal pose, not the world map."""
    def __init__(self,c):
        self.cfg=c;self.cell=START;self.heading=0;self.known={};self.visited=set();self.goal=None;self.phase='SEARCH';self.route=[]
    def observe(self,ranges,goal):
        self.visited.add(self.cell)
        for rel,reading in zip((-1,0,1),ranges):
            h=(self.heading+rel)%4;n=neighbor(self.cell,h)
            offset=self.cfg.length/2 if rel==0 else self.cfg.width/2
            self.known[edge(self.cell,n)]=not inside(n) or reading<self.cfg.pitch-offset
        if goal and self.goal is None:self.goal=self.cell
    def plan(self,targets,weighted=False):
        start=(self.cell,self.heading);q=[(0,start)];cost={start:0};prev={}
        while q:
            g,s=heapq.heappop(q)
            if g!=cost[s]:continue
            cell,h=s
            if cell in targets:
                path=[]
                while s!=start:path.append(s);s=prev[s]
                return path[::-1]
            for nh in range(4):
                n=neighbor(cell,nh)
                if not inside(n) or self.known.get(edge(cell,n)) is not False:continue
                turns=min((nh-h)%4,(h-nh)%4);ng=g+(1.2+.65*turns if weighted else 1);ns=(n,nh)
                if ng<cost.get(ns,float('inf')):cost[ns]=ng;prev[ns]=s;heapq.heappush(q,(ng,ns))
        return []
    def next_action(self):
        if self.phase=='SEARCH' and self.goal is not None:self.phase='RETURN'
        if self.phase=='RETURN' and self.cell==START:
            if self.heading!=0:return ('turn',self.cell,0)
            self.phase='SPEED'
        if self.phase=='SPEED' and self.cell==self.goal:self.phase='DONE';self.route=[];return None
        if self.phase=='SEARCH':
            rear=(self.heading+2)%4
            if inside(neighbor(self.cell,rear)) and edge(self.cell,neighbor(self.cell,rear)) not in self.known:return ('turn',self.cell,rear)
            targets={(x,y) for x in range(N) for y in range(N)}-self.visited
        else:targets={START if self.phase=='RETURN' else self.goal}
        self.route=self.plan(targets,self.phase!='SEARCH')
        if not self.route:self.phase='FAILED';return None
        n,h=self.route[0];return ('move',n,h)
class Simulation:
    def __init__(self,seed=42,c=None):
        self.c=c or Config();self.world=World(seed,self.c);self.nav=Navigation(self.c);self.body=Body(Pose(*center(START,self.c),angle(0)),self.c)
        self.time=0.;self.run_time=0.;self.touches=0;self.action=None;self.mode='idle';self.action_time=0.;self.trace=deque(maxlen=6000);self.points=deque(maxlen=3000);self.rays=[];self.steps=0;self.error='';self.observe()
    @property
    def phase(self):return self.nav.phase
    def observe(self):
        self.rays=scan(self.body.pose,self.c,self.world.rects);self.nav.observe([r[3] for r in self.rays],self.world.goal_sensor(self.body.pose))
    def fail(self,reason):self.nav.phase='FAILED';self.error=reason;self.body.left=self.body.right=0.
    def tick(self,manual=None):
        if manual is None and self.phase in ('DONE','FAILED'):return
        c=self.c;p=self.body.pose
        if manual is not None:self.mode='manual';left,right=manual
        else:
            if self.action is None:
                self.action=self.nav.next_action();self.action_time=0.;self.mode='rotate'
                if self.action is None:return
            kind,cell,h=self.action; target=angle(h);err=wrap(target-p.theta)
            if self.mode=='rotate':
                if abs(err)<.012 and max(abs(self.body.left),abs(self.body.right))<.008:
                    if kind=='turn':self.finish();return
                    self.mode='drive'
                v=0.;w=clip(5*err,-4,4)
            else:
                x,y=center(cell,c);dx,dy=x-p.x,y-p.y;along=dx*math.cos(target)+dy*math.sin(target);cross=-dx*math.sin(target)+dy*math.cos(target)
                if math.hypot(dx,dy)<.003 and abs(err)<.025 and max(abs(self.body.left),abs(self.body.right))<.008:self.finish();return
                v=clip(5*along,-.07,c.speed_speed if self.phase=='SPEED' else c.search_speed);w=clip(5*err+12*cross,-3,3)
            left=v+c.track*w/2;right=v-c.track*w/2
            self.action_time+=c.dt
            if self.action_time>8:self.fail('Movement timeout');return
        ok=self.body.advance(left,right,self.world.rects);self.time+=c.dt
        if self.phase=='SPEED' and manual is None:self.run_time+=c.dt
        if not ok:
            self.touches+=1;self.fail('Chassis touched a wall');return
        self.steps+=1
        if self.steps%5==0:
            p=self.body.pose;self.trace.append((p.x,p.y));self.rays=scan(p,c,self.world.rects)
            for x,y,a,d in self.rays:
                if d<c.range_max:self.points.append((x+d*math.cos(a),y+d*math.sin(a)))
        if self.time>=360:self.fail('Six-minute movement budget exhausted')
    def finish(self):
        _,cell,h=self.action;self.nav.cell=cell;self.nav.heading=h;self.action=None;self.mode='idle';self.observe()

def test(count):
    import time
    c=Config(); b=Body(Pose(0,0,0),c)
    for _ in range(100):assert b.advance(.15,.15,[])
    assert .13<b.pose.x<.15 and abs(b.pose.y)<1e-9
    b=Body(Pose(0,0,0),c)
    for _ in range(100):assert b.advance(.1,-.1,[])
    assert abs(b.pose.x)<1e-9 and 2<b.pose.theta<2.3
    assert abs(raycast(0,0,0,[(.2,-.1,.21,.1)],1)-.2)<1e-9
    b=Body(Pose(0,0,0),c); contact=False
    for _ in range(200):
        if not b.advance(.2,.2,[(.1,-.2,.11,.2)]):contact=True;break
    assert contact and b.pose.x<.05
    times=[];start=time.monotonic()
    for seed in range(count):
        s=Simulation(seed)
        for _ in range(36500):
            s.tick()
            if s.phase in ('DONE','FAILED'):break
        assert s.phase=='DONE' and s.touches==0 and s.world.goal_sensor(s.body.pose),(seed,s.phase,s.error)
        times.append(s.time)
    print(f'PASS: straight drive, rotation, raycast, chassis collision; {count}/{count} mazes completed, 0 contacts; simulated time {min(times):.2f}–{max(times):.2f}s; runtime {time.monotonic()-start:.1f}s')

class App:
    def __init__(self,root):
        import tkinter as tk
        from tkinter import ttk
        self.root=root;root.title('Nano-Labyrinth v0.2 | continuous drive');self.running=False;self.manual=False
        self.seed=tk.StringVar(value='42');self.reveal=tk.BooleanVar(value=False);self.cloud=tk.BooleanVar(value=True);self.rate=tk.IntVar(value=5);self.left=tk.DoubleVar(value=0);self.right=tk.DoubleVar(value=0)
        bar=ttk.Frame(root,padding=6);bar.pack(fill='x')
        ttk.Label(bar,text='Seed').pack(side='left');ttk.Entry(bar,textvariable=self.seed,width=6).pack(side='left')
        for name,cmd in [('Reset',self.reset),('Run / pause',self.toggle),('Step 0.1 s',self.step),('Manual sandbox',self.switch_manual)]:ttk.Button(bar,text=name,command=cmd).pack(side='left')
        ttk.Checkbutton(bar,text='Reveal',variable=self.reveal,command=self.draw).pack(side='left');ttk.Checkbutton(bar,text='Points',variable=self.cloud,command=self.draw).pack(side='left')
        self.canvas=tk.Canvas(root,width=850,height=530,bg='#101c2d',highlightthickness=0);self.canvas.pack(fill='both',expand=True)
        controls=ttk.Frame(root,padding=6);controls.pack(fill='x');ttk.Label(controls,text='Animation multiplier').pack(side='left');ttk.Scale(controls,from_=1,to=20,variable=self.rate,length=120).pack(side='left')
        for label,var in [('Left wheel',self.left),('Right wheel',self.right)]:
            ttk.Label(controls,text=label).pack(side='left');ttk.Scale(controls,from_=-.35,to=.35,variable=var,length=110).pack(side='left')
        ttk.Button(controls,text='Brake',command=self.brake).pack(side='left');self.reset();root.after(30,self.loop)
    def brake(self):self.left.set(0);self.right.set(0)
    def reset(self):
        self.running=False;self.manual=False;self.brake()
        try:seed=int(self.seed.get())
        except ValueError:seed=42;self.seed.set('42')
        self.s=Simulation(seed);self.draw()
    def switch_manual(self):self.reset();self.manual=True;self.reveal.set(True);self.draw()
    def toggle(self):self.running=not self.running
    def advance(self,n):
        for _ in range(n):
            if self.s.phase in ('DONE','FAILED'):self.running=False;break
            self.s.tick((self.left.get(),self.right.get()) if self.manual else None)
    def step(self):self.running=False;self.advance(10);self.draw()
    def loop(self):
        if self.running:self.advance(max(1,self.rate.get())*3);self.draw()
        self.root.after(30,self.loop)
    def draw(self):
        a=self.canvas;a.delete('all');s=self.s;c=s.c;n=s.nav;p=s.body.pose;scale=320;off=24
        def xy(x,y):return off+x*scale,off+y*scale
        for x in range(8):
            for y in range(8):
                cell=(x,y);fill='#203d48' if cell in n.visited else '#182638'
                if cell==n.goal or (self.reveal.get() and cell in s.world.maze.goal):fill='#74602a'
                a.create_rectangle(*xy(x*c.pitch,y*c.pitch),*xy((x+1)*c.pitch,(y+1)*c.pitch),fill=fill,outline='#304155')
        for cell,h,seg in s.world.segments:
            boundary=not inside(neighbor(cell,h));known=n.known.get(edge(cell,neighbor(cell,h))) is True
            if boundary or known or self.reveal.get():a.create_line(*xy(*seg[:2]),*xy(*seg[2:]),fill='#e4e9ed' if known or boundary else '#687789',width=max(2,c.wall*scale))
        if self.cloud.get():
            for x,y in s.points:
                u,v=xy(x,y);a.create_oval(u-1.5,v-1.5,u+1.5,v+1.5,fill='#64b5ff',outline='')
        if len(s.trace)>1:a.create_line(*[v for q in s.trace for v in xy(*q)],fill='#3bc6ad',width=2)
        route=[(p.x,p.y)]+[center(cell,c) for cell,h in n.route]
        if len(route)>1 and not self.manual:a.create_line(*[v for q in route for v in xy(*q)],fill='#ffb85c',dash=(4,3),width=2)
        for x,y,ang,d in s.rays:a.create_line(*xy(x,y),*xy(x+d*math.cos(ang),y+d*math.sin(ang)),fill='#64b5ff',dash=(3,3))
        a.create_polygon(*[v for q in footprint(p,c) for v in xy(*q)],fill='#4f8de8',outline='white');a.create_line(*xy(p.x,p.y),*xy(p.x+.065*math.cos(p.theta),p.y+.065*math.sin(p.theta)),fill='white',width=2,arrow='last')
        lines=['CONTINUOUS DRIVE v0.2',f'Phase: {"MANUAL" if self.manual else s.phase}',f'Motion: {s.mode}',f'Cell: {n.cell}  visited: {len(n.visited)}/64',f'Pose: {p.x:.3f}, {p.y:.3f} m',f'Heading: {math.degrees(p.theta):.1f}°',f'Wheels: {s.body.left:.3f}, {s.body.right:.3f} m/s',*[f'{label}: {r[3]*1000:.0f} mm' for label,r in zip(('Left','Front','Right'),s.rays)],f'Movement time: {s.time:.2f} s',f'Speed run: {s.run_time:.2f} s',f'Contacts: {s.touches}',f'Estimated score time: {s.run_time+(s.time+60)/60+3*s.touches:.2f} s','Ideal pose; no sensor noise',s.error]
        for i,line in enumerate(lines):a.create_text(510,25+i*27,text=line,anchor='w',fill='#e1eaf5',font=('TkDefaultFont',11,'bold' if i==0 else 'normal'))

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--test',action='store_true');parser.add_argument('--count',type=int,default=20);args=parser.parse_args()
    if args.test:test(args.count)
    else:
        import tkinter as tk
        root=tk.Tk();App(root);root.mainloop()
