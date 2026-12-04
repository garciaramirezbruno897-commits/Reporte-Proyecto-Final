import tkinter as tk
import random
from tkinter import ttk, messagebox
try:
    import serial
    from serial.tools import list_ports
except ImportError:
    serial = None
    list_ports = None

from software_reference import bellman_parallel, EDGES, path_mask

def ports():
    return [p.device for p in list_ports.comports()] if list_ports else []

class App:
    def __init__(self, root):
        self.root=root; self.port=None; self.buf=bytearray(); self.have_packet=False
        root.title('Green Corridor V4.2 | City street control center')
        root.minsize(920, 740)
        self.demo_token=0; self.weights=[1]*112; self.live_weights=self.weights[:]; self.last=None; self.editing=False
        bar=ttk.Frame(root); bar.pack(padx=10,pady=10)
        self.ports=ttk.Combobox(bar,values=ports(),width=12); self.ports.pack(side='left')
        ttk.Button(bar,text='Refresh',command=lambda:self.ports.configure(values=ports())).pack(side='left')
        ttk.Button(bar,text='Connect',command=self.connect).pack(side='left')
        self.fields=[]
        for label,value,maximum in [('Origin',0,63),('Destination',63,63)]:
            ttk.Label(bar,text=label).pack(side='left',padx=3)
            v=tk.StringVar(value=str(value)); self.fields.append(v)
            ttk.Spinbox(bar,from_=0,to=maximum,textvariable=v,width=4).pack(side='left')
        ttk.Button(bar,text='Calculate',command=self.send).pack(side='left',padx=6)
        ttk.Button(bar,text='Offline demo',command=self.demo).pack(side='left',padx=6)
        controls=ttk.Frame(root); controls.pack()
        self.edit_cost=tk.IntVar(value=0); self.closed=tk.IntVar(value=5); self.congested=tk.IntVar(value=12)
        for label,var,maxval in [('Click street: weight',self.edit_cost,15),('Closed count',self.closed,112),('Congested count',self.congested,112)]:
            ttk.Label(controls,text=label).pack(side='left'); ttk.Spinbox(controls,from_=0,to=maxval,textvariable=var,width=4).pack(side='left',padx=4)
        ttk.Button(controls,text='Random traffic',command=self.randomize).pack(side='left')
        ttk.Button(controls,text='Clear traffic',command=self.clear).pack(side='left')
        self.status=tk.StringVar(value='Disconnected - no FPGA data'); ttk.Label(root,textvariable=self.status).pack()
        self.canvas=tk.Canvas(root,width=680,height=620,bg='#b8c9ad',highlightthickness=0); self.canvas.pack(padx=10,pady=10)
        self.draw(0,63,self.weights,0,0,0,0); self.canvas.bind("<Button-1>",self.click)
        ttk.Label(root,text='Blue: origin | Red: destination | Green: route | White vehicle | Amber: congestion | Red road: closed | Click street to edit').pack(pady=6)
        root.after(40,self.poll)
        root.protocol('WM_DELETE_WINDOW',self.close)
    def connect(self):
        try:
            self.demo_token+=1; self.editing=False
            if not serial: raise ValueError("Install pyserial for FPGA mode")
            if self.port: self.port.close()
            self.port=serial.Serial(self.ports.get(),115200,timeout=0,write_timeout=1); self.buf.clear(); self.have_packet=False; self.status.set('Connected; waiting for FPGA telemetry')
        except Exception as e: self.port=None; messagebox.showerror('Serial',str(e))
    def send(self):
        try:
            a=[int(v.get()) for v in self.fields]
            if not all(0<=v<=m for v,m in zip(a,[63,63])): raise ValueError('Invalid node or cost')
            if not self.port: raise ValueError('Connect first')
            self.port.write(bytes([192]+a+self.weights)); self.editing=False
        except Exception as e: messagebox.showerror('Command',str(e))
    def demo(self):
        try:
            o,d=[int(v.get()) for v in self.fields]
            if not 0<=o<64 or not 0<=d<64:raise ValueError('Invalid nodes')
            if self.port:self.port.close();self.port=None
            self.demo_token+=1;token=self.demo_token;w=self.weights[:]
            eta,path=bellman_parallel(o,d,w);mask=path_mask(path)
            def step(i):
                if token!=self.demo_token:return
                v=path[i] if path else o
                self.status.set(f'OFFLINE | {o} to {d} | Cost: {eta} | '+('No route' if not path else 'Arrived' if i==len(path)-1 else 'Moving'))
                self.draw(o,d,w,v,3 if path else 32,mask,0)
                if i+1<len(path):self.root.after(500,lambda:step(i+1))
            step(0)
        except Exception as e:messagebox.showerror('Demo',str(e))
    def refresh_edit(self):
        self.demo_token+=1; self.editing=True
        try:o,d=[int(v.get()) for v in self.fields];assert 0<=o<64 and 0<=d<64
        except Exception:o,d=0,63
        self.draw(o,d,self.weights,o,0,0,0)
        self.status.set(f'Edited scenario: {self.weights.count(0)} closed, {sum(x>1 for x in self.weights)} congested. Calculate or Offline demo to apply.')
    def clear(self):
        self.weights=[1]*112;self.refresh_edit()
    def randomize(self):
        try:
            c,t=self.closed.get(),self.congested.get()
            if min(c,t)<0 or c+t>112:raise ValueError('Counts must be nonnegative and sum to at most 112')
            ids=random.sample(range(112),c+t);self.weights=[1]*112
            for i in ids[:c]:self.weights[i]=0
            for i in ids[c:]:self.weights[i]=random.randint(2,15)
            self.refresh_edit()
        except Exception as e:messagebox.showerror('Traffic',str(e))
    def click(self,event):
        try:
            w=self.edit_cost.get()
            if not 0<=w<=15:raise ValueError('Weight must be 0–15')
            xs=[55,130,215,300,385,475,565,640];ys=[48,120,200,280,360,440,510,580]
            def pos(n):return xs[n%8],ys[n//8]
            def distance(e):
                a,b=map(pos,e); dx=b[0]-a[0];dy=b[1]-a[1];t=max(.15,min(.85,((event.x-a[0])*dx+(event.y-a[1])*dy)/(dx*dx+dy*dy)))
                return (event.x-a[0]-t*dx)**2+(event.y-a[1]-t*dy)**2
            i=min(range(112),key=lambda i:distance(EDGES[i]))
            if distance(EDGES[i])<225:self.weights[i]=w;self.refresh_edit()
        except Exception as e:messagebox.showerror('Street',str(e))
    def draw(self,o,d,w,v,flags,mask,req):
        cv=self.canvas; cv.delete('all')
        xs=[55,130,215,300,385,475,565,640]
        ys=[48,120,200,280,360,440,510,580]
        def pos(n): return xs[n%8],ys[n//8]
        # City blocks and building footprints. All 112 graph edges remain roads.
        for r in range(7):
            for col in range(7):
                x,y=xs[col]+18,ys[r]+18; X,Y=xs[col+1]-18,ys[r+1]-18
                cv.create_rectangle(x,y,X,Y,fill='#d8dcc7',outline='#a8b49c')
                if (r*7+col)%11==3:
                    cv.create_rectangle(x+3,y+3,X-3,Y-3,fill='#93b583',outline='')
                    for t in (0.28,0.72):
                        xx=x+(X-x)*t; yy=(y+Y)/2
                        cv.create_oval(xx-5,yy-5,xx+5,yy+5,fill='#54835a',outline='')
                else:
                    for t in (0,1):
                        l=x+4+t*(X-x)/2; rr=x+(t+1)*(X-x)/2-4
                        cv.create_rectangle(l,y+5,rr,Y-5,fill=['#a9a6a0','#c6ad95','#b4bdc1'][(r+col+t)%3],outline='#92968e')
        for y in ys:
            cv.create_line(xs[0],y,xs[-1],y,fill='#e9e5d8',width=34)
            cv.create_line(xs[0],y,xs[-1],y,fill='#505961',width=27)
            cv.create_line(xs[0],y,xs[-1],y,fill='#e2d6a5',width=1,dash=(7,7))
        for x in xs:
            cv.create_line(x,ys[0],x,ys[-1],fill='#e9e5d8',width=34)
            cv.create_line(x,ys[0],x,ys[-1],fill='#505961',width=27)
            cv.create_line(x,ys[0],x,ys[-1],fill='#e2d6a5',width=1,dash=(7,7))
        for i in range(64):
            x,y=pos(i)
            cv.create_rectangle(x-13,y-13,x+13,y+13,fill='#505961',outline='')
        for k,(a,b) in enumerate(EDGES):
            x,y=pos(a);X,Y=pos(b)
            if w[k]!=1:
                cv.create_line(x+(X-x)*.18,y+(Y-y)*.18,x+(X-x)*.82,y+(Y-y)*.82,fill='#c12828' if w[k]==0 else '#e89c24',width=16)
                cv.create_text((x+X)/2,(y+Y)/2,text='X' if w[k]==0 else str(w[k]),fill='white',font=('Arial',9,'bold'))
            if flags&3==3 and mask>>k&1:cv.create_line(x,y,X,Y,fill='#35dc8b',width=5)
        for i in range(64):
            x,y=pos(i)
            color='#d6dce1'
            if req>>i&1:
                cv.create_rectangle(x+8,y-17,x+15,y-5,fill='#222b31',outline='')
                cv.create_oval(x+9,y-16,x+14,y-11,fill='#ffc34b',outline='')
            if i in (o,d):
                cv.create_oval(x-13,y-13,x+13,y+13,fill='#226bc2' if i==o else '#c84944',outline='white',width=2)
                color='white'
            cv.create_text(x,y,text=str(i),fill=color,font=('Arial',9,'bold'))
        if flags&2:
            x,y=pos(v)
            cv.create_rectangle(x-10,y+5,x+10,y+15,fill='white',outline='#26343c',width=1)
            cv.create_rectangle(x-2,y+6,x+2,y+14,fill='#d84b44',outline='')
            cv.create_rectangle(x-5,y+8,x+5,y+12,fill='#d84b44',outline='')
        cv.create_text(55,12,text='SIMULATED CITY  /  64 INTERSECTIONS',anchor='w',fill='#253e35',font=('Arial',12,'bold'))
        cv.create_text(640,608,text='Virtual street network • not a real map',anchor='e',fill='#34463d',font=('Arial',9))
    def poll(self):
        try:
            if self.port:
                incoming=self.port.read(self.port.in_waiting or 1)
                if incoming:
                    self.buf.extend(incoming)
                    if not self.have_packet:self.status.set('Serial bytes received; waiting for a valid FPGA packet')
                while len(self.buf)>=2:
                    j=self.buf.find(b'\xa6\x5a')
                    if j<0:self.buf[:]=self.buf[-1:];break
                    del self.buf[:j]
                    if len(self.buf)<90:break
                    p=self.buf[2:90]
                    if max(p[0],p[1],p[2])>63 or p[3]>63 or p[7]!=4 or any(p[86:]):
                        del self.buf[0];continue
                    del self.buf[:90]
                    self.have_packet=True
                    o,d,v,f=p[:4];eta=int.from_bytes(p[4:6],'little');hops=p[6]
                    w=[(p[30+i//2]>>(4*(i%2)))&15 for i in range(112)]
                    state='Arrived' if f&16 else 'No route' if f&32 else 'Moving' if f&8 else 'Calculating' if f&4 else 'Ready' if f&1 else 'Idle'
                    if self.editing:continue
                    self.status.set(f'FPGA: {state} | {o} → {d} | Cost: {eta if f&3==3 else "--"} | Hops: {hops}')
                    self.draw(o,d,w,v,f,int.from_bytes(p[8:22],'little'),int.from_bytes(p[22:30],'little'))
        except Exception as e:
            self.status.set(str(e)); self.port.close();self.port=None
        self.root.after(40,self.poll)
    def close(self):
        if self.port: self.port.close()
        self.root.destroy()

if __name__=='__main__':
    root=tk.Tk(); App(root); root.mainloop()
