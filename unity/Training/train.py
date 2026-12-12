"""Distil synthetic driving demonstrations into two compact ReLU policies. No evaluation trajectories."""
from pathlib import Path
import numpy as np
from sklearn.neural_network import MLPRegressor
from threadpoolctl import threadpool_limits
root=Path(__file__).resolve().parents[1]
out=root/'Aster/Assets/Resources/Policy.bytes'
out.parent.mkdir(parents=True,exist_ok=True)
rng=np.random.default_rng(334)
def fit(x,y,widths,epochs):
    order=rng.permutation(len(y))
    test,train=order[:4000],order[4000:]
    net=MLPRegressor(hidden_layer_sizes=widths,activation='relu',solver='adam',learning_rate_init=.003,max_iter=1,
                     alpha=.00001,batch_size=384,random_state=334,shuffle=False)
    best=1e10
    for i in range(epochs):
        if i==int(epochs*.7):net._optimizer.learning_rate=.00042
        if i==int(epochs*.9):net._optimizer.learning_rate=.00012
        rng.shuffle(train)
        net.partial_fit(x[train],y[train])
        error=abs(net.predict(x[test])-y[test])
        if error.mean()<best:
            best=error.mean()
            packed=b''.join(np.ascontiguousarray(a,dtype='<f4').tobytes() for pair in zip(net.coefs_,net.intercepts_) for a in pair)
        if i%12==0:print('epoch',i,'held out MAE',best,flush=True)
    return packed
with threadpool_limits(limits=1):
    n=64000
    forward=np.clip(rng.normal(5.6,1.4,n),1,10)
    left=rng.uniform(-6,6,n)
    left[:n//2]*=.12
    steering=np.clip(np.arctan(5.75*left/(forward**2+left**2)),-.62,.62)
    x=np.column_stack([forward/6,left/6])
    st=fit(x,steering,(24,16),55)
    n=165000
    def r():return rng.uniform(size=n)
    speed=22*r()**1.4
    cap=np.where(r()<.65,13.4,21.)
    grip=rng.choice([1.,.7,.3,.1],n,p=[.76,.12,.08,.04])
    limit=cap*np.minimum(1,np.sqrt(grip/.7))
    k=rng.choice([0,1/62,1/8,1/10,1/4.25,1/7.75],n)
    dist=np.where(k==0,115,np.where(r()<.22,0,115*r()**2.4))
    gap=np.where(r()<.32,90,90*r()**2.2)
    lead=np.where((r()<.57)|(gap==90),0,21*r())
    goal=np.where(r()<.8,90,90*r()**2)
    # Concentrate on the difficult changes of speed rather than saturated emergency labels.
    a=np.minimum(1.5,3.43*grip);b=np.minimum(2.,4.41*grip)
    bend=np.sqrt(np.minimum(2.45,2.55*grip)/np.maximum(.0001,k)+2*dist*np.minimum(1.85,2.05*grip))
    choice=r()
    speed=np.where(choice<.22,np.clip(bend+r()*6-3,0,22),speed)
    speed=np.where((choice>=.22)&(choice<.38),r()*3.,speed)
    speed=np.where((choice>=.38)&(choice<.58),np.clip(limit+r()*8-4,0,22),speed)
    speed=np.where((choice>=.58)&(choice<.69),0,speed)
    desired=2.2+np.maximum(0,1.56*speed+speed*(speed-lead)/(2*np.sqrt(a*b)))
    gap=np.where((choice>.7)&(choice<.87),np.clip(desired*(.55+r()),.06,90),gap)
    lead=np.where(gap>=90,0,lead)
    force=a*(1-(speed/np.minimum(limit,bend))**4-np.where(gap>=90,0,(desired/np.maximum(.1,gap))**2))
    force=np.minimum(force,np.where(goal>=90,10,1.7*(np.minimum(goal*1.2,np.sqrt(2.6*goal))-speed)))
    x=np.column_stack((speed/20,cap/20,grip,np.sqrt(dist/115),np.sqrt(k*4),np.sqrt(gap/90),lead/20,np.sqrt(goal/90),
                       (speed-lead)/20,speed**2/400))
    ac=fit(x,np.clip(force,-8,2),(48,32),64)
    assert len(st+ac)==2618*4
    temp=out.with_suffix(".tmp")
    temp.write_bytes(st+ac)
    temp.replace(out)
    print(len(st+ac)//4,'trained parameters')
