#!/usr/bin/env python3
"""Ubuntu keyboard and mouse controller. Only the Pi publishes ROS commands."""
import argparse,io,json,os,queue,shlex,subprocess,sys,tarfile,threading,time,uuid
from pathlib import Path
from motion import FORMAT,ZERO,summary,validate

ROOT=Path(__file__).resolve().parent
FILES=['bootstrap.sh','robot.py','safety.py','motion.py','config/hardware.json','vendor/create_msgs']
def bundle(route):
    buf=io.BytesIO()
    with tarfile.open(fileobj=buf,mode='w:gz') as tar:
        for name in FILES:tar.add(ROOT/name,arcname=name)
        if route is not None:
            data=json.dumps(validate(route)).encode()
            info=tarfile.TarInfo('route.json')
            info.size=len(data)
            tar.addfile(info,io.BytesIO(data))
    return buf.getvalue()

def store(route,out):
    data=json.dumps(validate(route),indent=1).encode()
    (out/'route.json').write_bytes(data)
    active=ROOT/'recordings'
    active.mkdir(exist_ok=True)
    tmp=active/(out.name+'.tmp')
    tmp.write_bytes(data)
    os.replace(tmp,active/'latest.json')

def command(keys,slow):
    if 'stop' in keys:return ZERO
    turn=int('left' in keys)-int('right' in keys)
    if 'up' in keys:return (.034 if slow else .080,turn*(.105 if slow else .18))
    return (0.,turn*(.24 if slow else .45))

class Panel:
    def __init__(self,root,mode):
        import tkinter as tk
        self.root=root
        self.teach=mode=='teach'
        self.mode=mode
        self.frames=queue.Queue()
        self.held=set()
        self.release={}
        self.mouse=set()
        self.seq=0
        self.op=''
        self.gate=-1
        self.echo=0.
        self.state='connecting'
        self.slow=False
        self.quit=False
        self.closed=False
        self.last=time.monotonic()
        self.focus=True
        root.title('Lab 7   /   '+mode.upper())
        root.configure(bg='#101c2b',padx=22,pady=16)
        root.protocol('WM_DELETE_WINDOW',self.abort)
        def label(text,size=12,color='#d2dce9'):
            a=tk.Label(root,text=text,bg='#101c2b',fg=color,font=('DejaVu Sans',size),anchor='w')
            a.pack(fill='x',pady=4)
            return a
        label('LAB 7     /     '+{'teach':'TEACH','play':'REPLAY   /   ENTER AT STATIONS','auto':'REPLAY   /   TIMED STATIONS'}[mode],12,'#6de2d0')
        self.heading=label('Waiting for base...',20,'white')
        self.detail=label('Keep the car at X. Controls are locked.')
        self.meter=label('0.000 m      0.0 deg',14)
        self.station=label('Stations    -',12,'#fbd08f')
        grid=tk.Frame(root,bg='#101c2b')
        grid.pack(fill='x',pady=6)
        def button(text,row,col,fn=None,keys=None,color='#27445e',span=1):
            b=tk.Button(grid,text=text,font=('DejaVu Sans',12,'bold'),bg=color,fg='white',
                        activebackground='#35748e',activeforeground='white',relief='flat',
                        width=14,height=2,takefocus=0,command=fn)
            b.grid(row=row,column=col,columnspan=span,padx=3,pady=3,sticky='ew')
            if keys:
                b.bind('<ButtonPress-1>',lambda e:self.pointer(keys))
                b.bind('<ButtonRelease-1>',lambda e:self.pointer([]))
                b.bind('<Leave>',lambda e:self.pointer([]))
            return b
        for j in range(3):grid.grid_columnconfigure(j,weight=1)
        if self.teach:
            button('Arc left',0,0,keys=['left','up'])
            button('W   Forward',0,1,keys=['up'])
            button('Arc right',0,2,keys=['right','up'])
            button('A   Spin left',1,0,keys=['left'])
            button('S   Brake',1,1,self.pause,keys=['stop'],color='#824740')
            button('D   Spin right',1,2,keys=['right'])
            self.speed=button('1 / 2   Normal',2,0,self.toggle)
            button('Enter   Mark station',2,1,lambda:self.action('enter'),color='#15665d',span=2)
            button('F   Finish and save',3,0,lambda:self.action('finish'),span=3)
        else:
            button('Enter   Start / continue',0,0,lambda:self.action('enter'),span=3,color='#15665d')
        button('Space   Brake / pause',4,0,self.pause,span=2)
        button('Esc   Abort',4,2,self.abort,color='#a53239')
        label('Hold to drive. Release to brake. W+A / W+D for curves.' if self.teach else
              'Watch the car. Space pauses, Enter resumes. Esc ends the run.',10)
        root.bind('<KeyPress>',self.press)
        root.bind('<KeyRelease>',self.lift)
        root.bind('<FocusOut>',self.focus_out)
        root.bind('<FocusIn>',lambda e:setattr(self,'focus',True))
        root.after(100,root.focus_force)
    def focus_out(self,e):
        if e.widget==self.root:
            self.focus=False
            self.pause()
    def pointer(self,keys):
        self.mouse=set(keys) if self.state=='teach' and self.focus else set()
    def toggle(self):
        self.slow=not self.slow
        self.speed.configure(text='1 / 2   '+('Fine' if self.slow else 'Normal'))
    def action(self,op):
        if self.state not in ('teach','ready','station','pause'):return
        self.seq+=1
        self.op=op
        self.mouse.clear()
    def pause(self):
        self.mouse.clear()
        self.held.clear()
        self.seq+=1
        self.op='pause'
    def abort(self):
        self.quit=True
        self.root.quit()
    def press(self,e):
        k=e.keysym.lower()
        if k in self.release:
            self.root.after_cancel(self.release.pop(k))
            return 'break'
        if k in self.held:return 'break'
        if k=='escape' or (k=='c' and e.state&4):self.abort()
        if k in ('space','s','down'):
            self.pause()
        elif self.focus and self.state not in ('connecting','done','brake'):
            if k in ('return','kp_enter'):self.action('enter')
            if k=='f' and self.teach:self.action('finish')
            if k in ('1','2') and self.teach and (k=='1')!=self.slow:self.toggle()
        self.held.add(k)
        return 'break'
    def lift(self,e):
        k=e.keysym.lower()
        def clear():
            self.held.discard(k)
            self.release.pop(k,None)
        self.release[k]=self.root.after_idle(clear)
        return 'break'
    def packet(self):
        keys={'w':'up','up':'up','a':'left','left':'left','d':'right','right':'right',
              'space':'stop','down':'stop','s':'stop'}
        cmd=ZERO
        if self.state=='teach' and self.focus:
            cmd=command({keys[k] for k in self.held if k in keys}|self.mouse,self.slow)
        return dict(seq=self.seq,op=self.op,gate=self.gate,echo=self.echo,cmd=cmd)
    def update(self,d):
        state=d['state']
        if d['gate']!=self.gate:
            self.op=''
            self.mouse.clear()
            self.held.difference_update({'up','w','a','left','d','right'})
        self.gate=d['gate']
        self.echo=d['stamp']
        self.state=state
        self.last=time.monotonic()
        text={'ready':'Enter to start','teach':'Hold a direction to drive','brake':'Settling...',
              'station':'Station '+d['info']+('   /   Timer running' if self.mode=='auto' else '   /   Enter to leave'),
              'run':'Following recording','pause':'Paused   /   Enter to resume','done':'Stopped   /   Saving log'}
        self.heading.configure(text=text[state])
        self.detail.configure(text=('Recorded '+str(d['total'])+' blocks    '+d['info'] if self.teach else
                                   'Block '+str(min(d['index']+1,d['total']))+' / '+str(d['total'])))
        self.meter.configure(text=f"{d['s']:.3f} m     {d['a']:.1f} deg     {d['cmd'][0]:.3f} m/s     {d['cmd'][1]:+.2f} rad/s")
        lights=' '.join('*' if b else '-' for b in d['flags'])
        marks='ABC'[:d['marks']] or '-'
        self.station.configure(text=(('Saved   '+marks+'       ') if self.teach else '')+'IR   '+lights)
        if not self.focus and state=='run':self.pause()

def main():
    p=argparse.ArgumentParser()
    g=p.add_mutually_exclusive_group()
    for k in ('teach','play','auto','local'):g.add_argument('--'+k,action='store_true')
    p.add_argument('--file',type=Path)
    a=p.parse_args()
    mode='play' if a.play else 'auto' if a.auto else 'teach'
    path=a.file or ROOT/'recordings/latest.json'
    if a.file and mode=='teach' and not a.local:p.error('--file requires --play, --auto or --local')
    h=json.loads((ROOT/'config/hardware.json').read_bytes())
    route=None
    if mode!='teach' or a.local and (a.file or path.exists()):
        if not path.is_file():p.error('No recording yet. Use python3 control.py first.')
        route=validate(json.loads(path.read_bytes()))
        print('Recording:',path,'| steps, metres, stations:',summary(route),flush=True)
    payload=bundle(route)
    if a.local:
        print('Offline OK',h['host'],len(payload),'bytes')
        return 0
    import tkinter as tk
    root=tk.Tk()
    ui=Panel(root,mode)
    uid=time.strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:8]
    out=ROOT/'runs'/uid
    out.mkdir(parents=True)
    if route:(out/'route.json').write_bytes(json.dumps(route).encode())
    remote='lab7_mobile/runs/'+uid
    ssh=['ssh','-T','-o','BatchMode=yes','-o','StrictHostKeyChecking=yes','-o','ConnectTimeout=7',
         '-o','ServerAliveInterval=2','-o','ServerAliveCountMax=2',h['host']]
    print(mode,h['host'],'|',out,flush=True)
    root.update()
    subprocess.run(ssh+['set -e; umask 077; mkdir -p lab7_mobile/runs; mkdir '+remote+
                         '; cd '+remote+'; tar xzf -'],input=payload,check=True,timeout=40)
    if ui.quit:return 2
    proc=subprocess.Popen(ssh+['cd '+remote+' && exec bash bootstrap.sh '+shlex.quote(h['ros_setup'])+' '+mode],
                   stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,start_new_session=True)
    steps=[]
    complete=[]
    def receive():
        with (out/'session.jsonl').open('wb') as log:
            for line in proc.stdout:
                log.write(line)
                log.flush()
                try:d=json.loads(line)
                except ValueError:
                    print(line.decode(errors='replace').rstrip(),flush=True)
                    continue
                if d['event']=='status':ui.frames.put(d)
                elif d['event']=='block':
                    steps.append(d['block'])
                    print('Recorded',len(steps),steps[-1]['kind'],steps[-1].get('name',''),flush=True)
                elif d['event']=='complete':complete.append(d['blocks'])
                else:print(d,flush=True)
    worker=threading.Thread(target=receive,daemon=True)
    worker.start()
    def send():
        try:
            if proc.poll() is not None:
                root.quit()
                return
            last=None
            while not ui.frames.empty():last=ui.frames.get_nowait()
            if last:ui.update(last)
            if ui.state=='done':
                if time.monotonic()-ui.last>10:ui.abort();return
            elif ui.echo and time.monotonic()-ui.last>.55:
                ui.abort()
                return
            proc.stdin.write((json.dumps(ui.packet())+'\n').encode())
            proc.stdin.flush()
            root.after(40,send)
        except Exception as e:
            print('Control interrupted',e,flush=True)
            ui.abort()
    try:
        root.after(0,send)
        root.mainloop()
    finally:
        try:
            proc.stdin.write(b'stop\n')
            proc.stdin.close()
        except OSError:pass
        root.destroy()
        try:proc.wait(timeout=12)
        except subprocess.TimeoutExpired:
            proc.terminate()
            proc.wait(timeout=5)
        worker.join(2)
    if proc.returncode or not complete or worker.is_alive():
        print('Stopped. Previous recording unchanged. Log:',out)
        return 2
    if mode=='teach':
        if complete!=[len(steps)]:raise ValueError('Incomplete transfer')
        recorded={'format':FORMAT,'source':uid,'steps':steps}
        store(recorded,out)
        print('Saved',summary(recorded),out/'route.json','\nReplay: python3 control.py --play')
    else:print('Playback complete')
    return 0

if __name__=='__main__':sys.exit(main())
