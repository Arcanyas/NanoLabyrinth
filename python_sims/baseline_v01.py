"""Nano-Labyrinth: dependency-free Tkinter discrete navigation simulator."""
import tkinter as tk
from tkinter import ttk
import random, heapq, math, sys
from collections import deque
N=8; CELL=180
DIR=((0,-1),(1,0),(0,1),(-1,0))
def neighbor(c,h):
    x,y=c; dx,dy=DIR[h]; return x+dx,y+dy
def inside(c): return 0<=c[0]<N and 0<=c[1]<N
def edge(a,b): return tuple(sorted((a,b)))
class Maze:
    def __init__(self,seed):
        rng=random.Random(seed); self.open=set(); start=(0,7); seen={start}; stack=[start]
        while stack:
            c=stack[-1]; opts=[neighbor(c,h) for h in range(4) if inside(neighbor(c,h)) and neighbor(c,h) not in seen]
            if not opts: stack.pop(); continue
            n=rng.choice(opts); self.open.add(edge(c,n)); seen.add(n); stack.append(n)
        candidates=[edge((x,y),neighbor((x,y),h)) for x in range(N) for y in range(N) for h in (1,2) if inside(neighbor((x,y),h)) and edge((x,y),neighbor((x,y),h)) not in self.open]
        rng.shuffle(candidates); self.open.update(candidates[:8]); gx,gy=rng.choice([(x,y) for x in range(7) for y in range(7) if not (x==0 and y==6)])
        self.goal={(gx+i,gy+j) for i in (0,1) for j in (0,1)}
        for c in self.goal:
            for h in range(4):
                n=neighbor(c,h)
                if n in self.goal: self.open.add(edge(c,n))
    def wall(self,c,h): return edge(c,neighbor(c,h)) not in self.open
    def range(self,c,h,offset):
        # Ideal axis-aligned ray from an offset sensor at a cell centre.
        d=CELL/2-offset
        while not self.wall(c,h): c=neighbor(c,h); d+=CELL
        return min(d,1200)
class Robot:
    def __init__(self,maze):
        self.maze=maze; self.c=(0,7); self.h=0; self.known={}; self.visited=set(); self.goal=None; self.phase='SEARCH'; self.time=0.; self.search_time=0.; self.run_time=0.; self.touches=0; self.trace=[self.c]; self.ranges=[]; self.route=[]; self.points=[]; self.observe()
    def observe(self):
        self.visited.add(self.c); self.ranges=[]
        for rel,offset in [(-1,45),(0,55),(1,45)]:
            h=(self.h+rel)%4; d=self.maze.range(self.c,h,offset); self.ranges.append(d)
            # Adjacent wall classification only; no direct ground-truth wall access.
            self.known[edge(self.c,neighbor(self.c,h))]=d<CELL/2-offset+CELL/2
            if d<1200:
                dx,dy=DIR[h]; self.points.append((self.c[0]+.5+dx*(d+offset)/CELL,self.c[1]+.5+dy*(d+offset)/CELL))
        if self.c in self.maze.goal: self.goal=self.c
    def plan(self,targets,weighted=False):
        start=(self.c,self.h); q=[(0,start)]; cost={start:0}; prev={}; end=None
        while q:
            g,s=heapq.heappop(q)
            if g!=cost[s]:continue
            c,h=s
            if c in targets: end=s; break
            for nh in range(4):
                n=neighbor(c,nh)
                if not inside(n) or self.known.get(edge(c,n)) is not False:continue
                turns=min((nh-h)%4,(h-nh)%4); ng=g+(.65+.45*turns if weighted else 1); ns=(n,nh)
                if ng<cost.get(ns,float('inf')):cost[ns]=ng;prev[ns]=s;heapq.heappush(q,(ng,ns))
        if end is None:return []
        path=[]
        while end!=start:path.append(end);end=prev[end]
        return path[::-1]
    def step(self):
        if self.phase in ('DONE','FAILED'):return
        if self.phase=='SEARCH':
            if self.goal is not None:self.phase='RETURN'
            else:
                # Observe rear by rotating if it has not been observed (normally entry edge known).
                rear=(self.h+2)%4
                if inside(neighbor(self.c,rear)) and edge(self.c,neighbor(self.c,rear)) not in self.known:
                    self.h=rear;self.time+=.9;self.observe();return
                targets={(x,y) for x in range(N) for y in range(N)}-self.visited
                self.route=self.plan(targets)
        if self.phase=='RETURN':
            if self.c==(0,7):
                self.time+=.45*min(self.h,4-self.h); self.search_time=self.time; self.phase='SPEED'; self.h=0;self.trace=[self.c];self.run_time=0.;self.observe()
            else:self.route=self.plan({(0,7)},True)
        if self.phase=='SPEED':
            if self.c==self.goal:self.phase='DONE';self.route=[];return
            self.route=self.plan({self.goal},True)
        if not self.route:self.phase='FAILED';return
        n,h=self.route.pop(0); turns=min((h-self.h)%4,(self.h-h)%4); dt=.65+.45*turns
        if self.maze.wall(self.c,h):self.touches+=1;self.phase='FAILED';return
        self.c=n;self.h=h;self.trace.append(n);self.time+=dt
        if self.phase=='SPEED':self.run_time+=dt
        self.observe()
class App:
    def __init__(self,root):
        self.root=root;root.title('Nano-Labyrinth | navigation lab');self.running=False;self.job=None;self.seed=tk.StringVar(value='42');self.reveal=tk.BooleanVar(value=False);self.cloud=tk.BooleanVar(value=True);self.delay=tk.IntVar(value=180)
        bar=ttk.Frame(root,padding=8);bar.pack(fill='x');ttk.Label(bar,text='Maze seed').pack(side='left');ttk.Entry(bar,textvariable=self.seed,width=7).pack(side='left');ttk.Button(bar,text='New maze',command=self.reset).pack(side='left');ttk.Button(bar,text='Step',command=self.step).pack(side='left');ttk.Button(bar,text='Run / pause',command=self.toggle).pack(side='left');ttk.Checkbutton(bar,text='Reveal maze',variable=self.reveal,command=self.draw).pack(side='left');ttk.Checkbutton(bar,text='Range points',variable=self.cloud,command=self.draw).pack(side='left')
        self.canvas=tk.Canvas(root,width=760,height=510,bg='#101c2d',highlightthickness=0);self.canvas.pack(fill='both',expand=True);ttk.Scale(root,from_=30,to=600,variable=self.delay).pack(fill='x',padx=15);ttk.Label(root,text='Animation delay (left = faster). Blue points = projected ToF hits.').pack();self.reset()
    def reset(self):
        self.running=False
        if self.job is not None:self.root.after_cancel(self.job);self.job=None
        try:seed=int(self.seed.get())
        except ValueError:seed=42;self.seed.set('42')
        self.robot=Robot(Maze(seed));self.draw()
    def step(self):self.robot.step();self.draw()
    def toggle(self):
        self.running=not self.running
        if self.running:self.tick()
        elif self.job is not None:self.root.after_cancel(self.job);self.job=None
    def tick(self):
        self.job=None
        if not self.running:return
        self.step()
        if self.robot.phase in ('DONE','FAILED'):self.running=False;return
        self.job=self.root.after(self.delay.get(),self.tick)
    def draw(self):
        a=self.canvas;a.delete('all');r=self.robot;S=54;O=25
        def xy(c):return O+(c[0]+.5)*S,O+(c[1]+.5)*S
        for x in range(N):
            for y in range(N):
                c=(x,y);x0=O+x*S;y0=O+y*S;fill='#203d48' if c in r.visited else '#182638'
                if c in r.maze.goal and (self.reveal.get() or c==r.goal):fill='#74602a'
                a.create_rectangle(x0,y0,x0+S,y0+S,fill=fill,outline='#304155')
                for h,coords in enumerate([(x0,y0,x0+S,y0),(x0+S,y0,x0+S,y0+S),(x0,y0+S,x0+S,y0+S),(x0,y0,x0,y0+S)]):
                    n=neighbor(c,h);known=r.known.get(edge(c,n));wall=not inside(n) or known is True or (self.reveal.get() and r.maze.wall(c,h))
                    if wall:a.create_line(*coords,fill='#e4e9ed' if known is True or not inside(n) else '#687789',width=3)
        if self.cloud.get():
            for x,y in r.points:
                px=O+x*S;py=O+y*S;a.create_oval(px-2,py-2,px+2,py+2,fill='#64b5ff',outline='')
        for p,q in zip(r.trace,r.trace[1:]):a.create_line(*xy(p),*xy(q),fill='#3bc6ad',width=2)
        path=[r.c]+[c for c,h in r.route]
        for p,q in zip(path,path[1:]):a.create_line(*xy(p),*xy(q),fill='#ffb85c',width=2,dash=(4,3))
        x,y=xy(r.c);a.create_rectangle(x-15,y-15,x+15,y+15,fill='#4f8de8',outline='white');dx,dy=DIR[r.h];a.create_line(x,y,x+dx*19,y+dy*19,fill='white',width=3,arrow='last')
        for rel,d in zip((-1,0,1),r.ranges):
            h=(r.h+rel)%4;dx,dy=DIR[h];offset=55 if rel==0 else 45;dist=(d+offset)/CELL*S;a.create_line(x+dx*offset/CELL*S,y+dy*offset/CELL*S,x+dx*dist,y+dy*dist,fill='#64b5ff',dash=(3,4))
        score=r.run_time+r.time/60+3*r.touches
        lines=['NANO-LABYRINTH',f'Phase: {r.phase}',f'Cell: {r.c}  Heading: {"NESW"[r.h]}',f'Visited: {len(r.visited)}/64',f'Left: {r.ranges[0]:.0f} mm',f'Front: {r.ranges[1]:.0f} mm',f'Right: {r.ranges[2]:.0f} mm',f'Maze time: {r.time:.2f} s',f'Speed run: {r.run_time:.2f} s',f'Contacts: {r.touches}',f'Time score*: {score:.2f} s','', 'Teal: travelled route','Orange: planned route','Blue: ToF measurements','* Estimated; no calibration time']
        for i,line in enumerate(lines):a.create_text(480,32+i*26,text=line,anchor='w',fill='#e1eaf5',font=('TkDefaultFont',12,'bold' if i==0 else 'normal'))
def test():
    for seed in range(200):
        r=Robot(Maze(seed))
        for _ in range(1000):
            if r.phase in ('DONE','FAILED'):break
            r.step()
        assert r.phase=='DONE',(seed,r.phase,r.c)
        assert r.touches==0
    print('PASS: 200 generated mazes, goal reached and speed run completed, no contacts (ideal discrete model).')
if __name__=='__main__':
    if '--test' in sys.argv:test()
    else:
        root=tk.Tk();App(root);root.mainloop()
