"""Time-aligned odometry + tag EKF. No IR input or simulator state."""
from collections import deque
from copy import deepcopy
from math import sin,cos,hypot,sqrt
from field import wrap,clamp

# Pose, wheel scale, yaw scale, carpet curvature, camera rotation, west-panel
# displacement, and six independent printed-tag depth factors.
N=14
class Fusion:
    def __init__(self,pose,field,hw,scale):
        self.field=field
        self.cx,self.cy=hw['base_from_camera'][:2]
        self.X=[*pose,scale,1.,0.,0.,0.]+[1.]*6
        sd=[.010,.010,.030,.014,.019,.036,.022,.080]+[.048]*6
        self.P=[[v*v if i==j else 0. for j in range(N)] for i,v in enumerate(sd)]
        self.pending=deque()
        self.last=-1.
        self.count=0
        self.rejections=0
        self.innovation=None
        self.scores=None
        self.fixed_yaw=False

    def fixed_camera(self):
        """Independent hypothesis at the calibrated hardware angle. Keep the
        same wheel history, tag data, observation noise and innovation gates.
        Eliminate the extra yaw variable, including its cross-covariances.
        """
        other=deepcopy(self)
        other.X[6]=0.
        other.P[6]=[0.]*N
        for row in other.P:
            row[6]=0.
        other.fixed_yaw=True
        return other

    def advance(self,t,ds,da):
        self.pending.append((t,ds,da))
        while self.pending and self.pending[0][0]<t-.5:
            self.propagate(*self.pending.popleft())

    def propagate(self,t,d,b):
        self.last=t
        if not d and not b:return
        X,P=self.X,self.P
        da=b*X[4]+d*X[5]
        a=X[2]+.5*da
        c,s=cos(a),sin(a)
        dx,dy=d*X[3]*c,d*X[3]*s
        X[0]+=dx
        X[1]+=dy
        X[2]=wrap(X[2]+da)
        # Sparse J P J' for midpoint integration.
        for i in range(N):
            v=P[i]
            h=v[4]*b+v[5]*d
            a=v[2]+.5*h
            v[0]+=c*d*v[3]-dy*a
            v[1]+=s*d*v[3]+dx*a
            v[2]+=h
        for i in range(N):
            h=P[4][i]*b+P[5][i]*d
            a=P[2][i]+.5*h
            P[0][i]+=c*d*P[3][i]-dy*a
            P[1][i]+=s*d*P[3][i]+dx*a
            P[2][i]+=h
        P[0][0]+=.000003*abs(d)+.0000004*abs(b)
        P[1][1]+=.000003*abs(d)+.0000004*abs(b)
        P[2][2]+=.000030*abs(d)+.000002*abs(b)
        P[3][3]+=.0000005*abs(d)
        P[4][4]+=.0000004*abs(b)
        P[5][5]+=.000004*abs(d)

    def motion_sigma(self):
        # Forward-project a private copy through the exposure delay.
        # Do not flush live history while a delayed observation may arrive.
        other=Fusion.__new__(Fusion)
        other.X=self.X[:]
        other.P=[row[:] for row in self.P]
        for step in self.pending:
            other.propagate(*step)
        return tuple(sqrt(other.P[k][k]) if other.P[k][k]>=0 else float('inf') for k in range(3))

    def pose(self):
        x,y,a,k,w,b=self.X[:6]
        for _,ds,da in self.pending:
            h=w*da+b*ds
            x+=ds*k*cos(a+.5*h)
            y+=ds*k*sin(a+.5*h)
            a+=h
        return x,y,wrap(a)

    def observe(self,stamp,key,fwd,left,*,joint=False):
        if stamp<=self.last or key not in '123456' or len(key)!=1:return False
        while self.pending and self.pending[0][0]<=stamp+.0001:
            self.propagate(*self.pending.popleft())
        self.last=stamp
        return self.update_current(key,fwd,left,joint=joint)

    def update_current(self,key,fwd,left,*,joint=False):
        """Evaluate a measurement on a state aligned to its exposure."""
        X,P=self.X,self.P
        x,y,a=X[:3]
        tx,ty=self.field.tags[key][:2]
        j=7+int(key)
        if key=='4': ty+=X[7]
        c,s=cos(a-X[6]),sin(a-X[6])
        u,v=fwd-self.cx,left-self.cy
        rx,ry=u*c-v*s,u*s+v*c
        wx=X[j]*rx+self.cx*cos(a)-self.cy*sin(a)
        wy=X[j]*ry+self.cx*sin(a)+self.cy*cos(a)
        d=hypot(wx,wy)
        if d<.25:return False
        c,s=wx/d,wy/d
        ex,ey=tx-x-wx,ty-y-wy
        # Linearized observation in ray-normal and ray-tangent coordinates.
        delta=[0.]*N
        checks=[]
        for ux,uy,noise in [(c,s,.005+.017*d),(-s,c,.002+.009*d)]:
            H=[(0,ux),(1,uy),(2,uy*wx-ux*wy),(6,ux*wy-uy*wx),(j,ux*rx+uy*ry)]
            if key=='4':H.append((7,-uy))
            nu=ux*ex+uy*ey
            ph=[sum(row[k]*v for k,v in H) for row in P]
            var=noise**2+sum(ph[k]*v for k,v in H)
            if joint:
                if not checks:
                    var0=var
                else:
                    # Full innovation covariance, including range/bearing
                    # correlation. Do this before fitting either component.
                    cross=sum(ph[k]*v for k,v in checks[0][0])
                    det=var0*var-cross*cross
                    a=checks[0][1]
                    self.joint_score=(sqrt(max(0.,(var*a*a-2*cross*a*nu+var0*nu*nu)/det))
                                      if det>0 else float('inf'))
            checks.append((H,nu,noise,abs(nu)/sqrt(max(var,1.e-10))))
        self.scores=[z[3] for z in checks]
        self.innovation=[round(z[1],5) for z in checks]
        if max(z[3] for z in checks)>5 or abs(checks[0][1])>.32 or (joint and self.joint_score>5):
            self.rejections+=1
            return False
        for H,nu,noise,z in checks:
            ph=[sum(row[k]*v for k,v in H) for row in P]
            var=noise**2*max(1.,z/2.)**2+sum(ph[k]*v for k,v in H)
            if var<=1.e-12: continue
            residual=nu-sum(delta[k]*v for k,v in H)
            for i in range(N):
                g=ph[i]/var
                delta[i]+=g*residual
                row=P[i]
                for l in range(N):row[l]-=g*ph[l]
        for i,v in enumerate(delta):X[i]+=v
        X[2]=wrap(X[2])
        for i,limit in enumerate((.045,.05,.09,.06,.20,.12,.12,.12,.12,.12,.12),3):
            centre=1. if i in (3,4) or i>=8 else 0.
            X[i]=centre+clamp(X[i]-centre,limit)
        self.count+=1
        return True

