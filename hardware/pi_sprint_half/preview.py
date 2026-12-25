"""Read-only view of LIVE2 detections. No motor interface or disk capture."""
import time
from collections import deque, Counter
import numpy as np
from center import detect, detail
from observer import stamp


def overlay(m,pair,info):
    n={'mono8':1,'rgb8':3,'bgr8':3,'rgba8':4,'bgra8':4}[m.encoding]
    im=np.frombuffer(m.data,np.uint8).reshape(480,m.step)[:,:640*n].reshape(480,640,n)
    rgb=np.broadcast_to(im[:,:,:3],(480,640,3))
    out=(rgb[:,:,::-1] if m.encoding.startswith('bgr') else rgb).copy()
    def dot(y,x,color):
        k=int(y)*480//100+2
        i=round(x)
        out[k-2:k+3,max(0,i-2):i+3]=color
    if pair:
        for y,l,r in pair.points:
            dot(y,l,(35,255,85))
            dot(y,r,(35,255,85))
            dot(y,(l+r)/2,(0,235,255))
    else:
        for name,color in [('rows',(255,170,30)),('secondary',(255,60,180))]:
            for y,l,r in info.get(name,[]):
                dot(y,l,color)
                dot(y,r,color)
    return b'P6\n640 480\n255\n'+out.tobytes()


def filtered(bands):
    """One horizontal slice per sampled level. White indicates a dark hit."""
    bits=np.stack([bands[y] for y in range(52,91)])
    display=np.repeat(bits,5,axis=0).astype(np.uint8)*255
    return b'P5\n640 195\n255\n'+display.tobytes()


class Window:
    def __init__(self,title):
        import tkinter as tk
        self.tk=tk
        self.root=tk.Tk()
        self.root.title(title+' | NO DRIVE | Esc closes')
        self.root.bind('<Escape>',lambda event:self.root.destroy())
        self.status=tk.Label(self.root,text='Waiting for camera',font=('Monospace',11,'bold'))
        self.status.grid(row=0,column=0,columnspan=2,pady=5)
        self.frame=tk.Label(self.root,bg='black')
        self.frame.grid(row=1,column=0,rowspan=4)
        self.filters={}
        for row,key,label in ((1,'primary','A   Dark pixels vs row brightness'),
                              (3,'local','B   Strip contrast vs nearby floor')):
            tk.Label(self.root,text=label+'    |    52-90% image height').grid(row=row,column=1)
            self.filters[key]=tk.Label(self.root,bg='black')
            self.filters[key].grid(row=row+1,column=1,padx=(8,0))
        self.legend=tk.Label(self.root)
        self.legend.grid(row=5,column=0,pady=4)
        tk.Label(self.root,text='White = filter response before pairing   |   Black = ignored').grid(row=5,column=1)
        self.stats=tk.Label(self.root)
        self.stats.grid(row=6,column=0,columnspan=2)
        self.recent=deque(maxlen=45)

    def put(self,label,data):
        photo=self.tk.PhotoImage(data=data,format='PPM')
        label.config(image=photo)
        label.image=photo

    def clear(self):
        self.recent.clear()
        self.status.config(text='No fresh image')
        self.legend.config(text='')
        self.stats.config(text='')
        for label in (self.frame,*self.filters.values()):
            label.config(image='')
            label.image=None

    def draw(self,m,pair,info,masks):
        self.put(self.frame,overlay(m,pair,info))
        for name,label in self.filters.items():
            self.put(label,filtered(masks[name]))
        self.status.config(text=info['source']+' | '+detail(info))
        self.legend.config(text=('Green = used pair    Cyan = measured midpoint' if pair
            else 'REJECTED candidates only    Orange = primary    Pink = local'))
        self.recent.append(info['source'])
        counts=Counter(self.recent)
        self.stats.config(text='Last %d images    primary %d    local %d    sparse %d    glare %d    edge %d    rejected %d' %
            (len(self.recent),counts['primary'],counts['local'],
             counts['local-sparse']+counts['primary-sparse'],counts['glare'],counts['edge'],counts['rejected']))


def show_failure(m,info):
    win=Window('LIVE2 STOP | exact rejected image')
    masks={}
    detect(m,{},masks)
    win.draw(m,None,info,masks)
    win.stats.config(text='Frozen stop image    |    Esc to close    |    No recording')
    win.root.mainloop()


def view():
    import rclpy
    from rclpy.qos import QoSProfile,ReliabilityPolicy
    from sensor_msgs.msg import Image
    win=Window('LIVE2 camera')
    rclpy.init(args=[])
    node=rclpy.create_node('live2_preview')
    frames=deque(maxlen=1)
    last=0.
    try:
        q=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
        node.create_subscription(Image,'/camera/image_raw',lambda m:frames.append(m),q)
        def step():
            nonlocal last
            rclpy.spin_once(node,timeout_sec=.002)
            if frames:
                m=frames.pop()
                t=stamp(m)
                if t>last and -.05<=time.time()-t<=.18:
                    info,masks={},{}
                    pair=detect(m,info,masks)
                    win.draw(m,pair,info,masks)
                    last=t
            if not -.05<=time.time()-last<=.2:
                win.clear()
            win.root.after(12,step)
        step()
        win.root.mainloop()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__=='__main__':
    view()
