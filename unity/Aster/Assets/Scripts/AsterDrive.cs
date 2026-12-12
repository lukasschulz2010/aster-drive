using UnityEngine;
using System;
using System.Collections.Generic;
using Unity.MLAgents.Policies;
using Unity.MLAgents.Actuators;
using Unity.MLAgents;

namespace Aster {
public sealed class AsterDrive : MonoBehaviour {
    public enum Driver { Route, Camera, Manual, Trainer }
    public Driver mode;
    public const float Dt=.02f;
    public float Speed => Mathf.Max(0,Vector3.Dot(body.linearVelocity,body.transform.forward));
    public float Progress {get;private set;}
    public float Lateral {get;private set;}
    public float Steer {get;private set;}
    public float Acceleration {get;private set;}
    public int NeuralTicks {get;private set;}
    public string EndReason {get;private set;}
    public Collider Ground => view.Ground;
    public DrivePolicy policy;
    CameraPolicy cnn;
    CityView view;Metro map;Route trip;Rigidbody body;
    WheelCollider[] tires=new WheelCollider[4];Transform[] rims;
    Camera spectator,sensor;
    RenderTexture rt;Texture2D texture;
    readonly byte[] rgb=new byte[12288];
    readonly List<int> loop=new List<int>{14,20,23,32,26,22};
    readonly List<int> stops=new List<int>();
    readonly List<int> edit=new List<int>();
    bool editing,showMap=true,paused,initialized,mixed;
    float noticeUntil;
    string notice;
    void Switch(Driver selected) {
        if(mode==selected)return;
        if(ticks>0)mixed=true;
        mode=selected;ticks=0;
    }
    int ticks,angle;
    float elapsed,stall,redDistance,hardBrake;
    float lastS;
    Traffic leadTest;
    AsterAgent trainer;
    readonly List<Traffic> cars=new List<Traffic>();
    readonly List<Walker> walkers=new List<Walker>();
    sealed class Traffic {
        public Route route;public float at,v,speed,origin;
        public Rigidbody rb;
    }
    sealed class Walker {public Rigidbody rb;public Crossing walk;public float phase;public Vector3 velocity;}
    public void Start(){
        if(initialized)return;initialized=true;
        Time.fixedDeltaTime=Dt;Time.maximumDeltaTime=.2f;Application.targetFrameRate=60;
        map=JsonUtility.FromJson<Metro>(Resources.Load<TextAsset>("Metro").text);
        policy=new DrivePolicy(Resources.Load<TextAsset>("Policy").bytes);
        cnn=new CameraPolicy(Resources.Load<TextAsset>("Camera").bytes);
        view=new CityView(map,transform);view.Build();
        body=new GameObject("Aster | neural vehicle").AddComponent<Rigidbody>();
        body.mass=1560;body.interpolation=RigidbodyInterpolation.Interpolate;
        body.collisionDetectionMode=CollisionDetectionMode.ContinuousDynamic;
        var box=body.gameObject.AddComponent<BoxCollider>();box.center=new Vector3(0,.83f,0);box.size=new Vector3(1.85f,1.18f,4.695f);
        rims=view.Coupe(body.transform);
        for(int i=0;i<4;i++){
            var t=new GameObject("Axle "+i).transform;t.SetParent(body.transform,false);
            t.localPosition=new Vector3(i%2==0?-.80f:.80f,.48f,i<2?1.4975f:-1.3775f);
            var wheel=tires[i]=t.gameObject.AddComponent<WheelCollider>();
            wheel.radius=.33f;wheel.mass=24;wheel.suspensionDistance=.24f;
            wheel.suspensionSpring=new JointSpring{spring=45000,damper=5500,targetPosition=.5f};
            wheel.forceAppPointDistance=.17f;
            wheel.ConfigureVehicleSubsteps(5,8,5);
        }
        body.centerOfMass=new Vector3(0,.46f,.02f);
        foreach(var child in body.GetComponentsInChildren<Transform>())child.gameObject.layer=2;
        body.gameObject.AddComponent<Contact>().owner=this;
        foreach(var car in map.traffic){
            var rb=Obstacle("Traffic",new Vector3(1.84f,1.44f,4.76f),.74f);
            view.Box(rb.transform,"Paint",new Vector3(0,.62f,0),new Vector3(1.84f,.83f,4.76f),car.rgb);
            view.Box(rb.transform,"Glass",new Vector3(0,1.17f,-.12f),new Vector3(1.55f,.55f,2.58f),0x294056);
            view.Box(rb.transform,"Roof",new Vector3(0,1.46f,-.12f),new Vector3(1.57f,.075f,2.58f),car.rgb);
            foreach(float side in new[]{-.7f,.7f}){
                view.Box(rb.transform,"Lamp",new Vector3(side,.76f,-2.39f),new Vector3(.37f,.16f,.03f),0xff381e);
                foreach(float z in new[]{-1.45f,1.45f})view.Box(rb.transform,"Tyre",new Vector3(side,.32f,z),new Vector3(.42f,.64f,.67f),0x18191b);
            }
            cars.Add(new Traffic{rb=rb,origin=car.s,speed=car.cruise,route=new Route(map,car.path)});
        }
        for(int i=0;i<map.walks.Length;i+=2){
            var rb=Obstacle("Pedestrian",new Vector3(.52f,1.75f,.52f),.875f);
            view.Box(rb.transform,"Coat",new Vector3(0,1.05f,0),new Vector3(.42f,.8f,.36f),i%4==0?0x44728d:0xe69254);
            view.Box(rb.transform,"Head",new Vector3(0,1.6f,0),Vector3.one*.28f,0xaf8367);
            view.Box(rb.transform,"Legs",new Vector3(0,.32f,0),new Vector3(.36f,.64f,.3f),0x2b3646);
            walkers.Add(new Walker{rb=rb,walk=map.walks[i]});
        }
        spectator=Camera.main;
        if(!spectator){spectator=new GameObject("Chase").AddComponent<Camera>();spectator.tag="MainCamera";}
        spectator.farClipPlane=740;spectator.nearClipPlane=.07f;
        sensor=new GameObject("Driver cameras").AddComponent<Camera>();sensor.enabled=false;
        sensor.cullingMask=~(1<<2);sensor.nearClipPlane=.05f;sensor.farClipPlane=380;sensor.aspect=2;
        if(SystemInfo.graphicsDeviceType!=UnityEngine.Rendering.GraphicsDeviceType.Null){
            rt=new RenderTexture(256,128,24);sensor.targetTexture=rt;
            texture=new Texture2D(256,128,TextureFormat.RGBA32,false);
        }
        stops.AddRange(loop);ResetDrive();
        if(Array.IndexOf(Environment.GetCommandLineArgs(),"--aster-train")>=0){
            mode=Driver.Trainer;var go=new GameObject("ML-Agents | Aster");go.SetActive(false);
            var bp=go.AddComponent<BehaviorParameters>();bp.BehaviorName="Aster";
            bp.BrainParameters.VectorObservationSize=12;bp.BrainParameters.ActionSpec=ActionSpec.MakeContinuous(2);
            bp.BehaviorType=BehaviorType.Default;
            trainer=go.AddComponent<AsterAgent>();trainer.drive=this;trainer.MaxStep=25000;
            var requester=go.AddComponent<DecisionRequester>();requester.DecisionPeriod=5;go.SetActive(true);
        }
    }
    static Rigidbody Obstacle(string name,Vector3 size,float height){
        var rb=new GameObject(name).AddComponent<Rigidbody>();rb.isKinematic=true;
        var shape=rb.gameObject.AddComponent<BoxCollider>();shape.size=size;shape.center=Vector3.up*height;return rb;
    }
    public void ResetDrive(){
        EndReason=null;paused=mixed=false;noticeUntil=0;elapsed=stall=hardBrake=0;ticks=NeuralTicks=0;leadTest=null;
        trip=map.Plan(map.start,stops);Progress=lastS=10;Lateral=Steer=Acceleration=0;
        body.isKinematic=false;body.collisionDetectionMode=CollisionDetectionMode.ContinuousDynamic;body.linearVelocity=body.angularVelocity=Vector3.zero;
        body.rotation=Quaternion.LookRotation(trip.Heading(10));body.position=trip.At(10)+trip.Heading(10)*1.3775f+Vector3.up*.08f;
        foreach(var w in tires){w.steerAngle=0;w.motorTorque=0;w.brakeTorque=700;}
        foreach(var item in cars){
            item.v=0;item.at=item.origin;item.rb.position=item.route.At(item.at);
            item.rb.rotation=Quaternion.LookRotation(item.route.Heading(item.at));
        }
        foreach(var p in walkers){p.phase=0;p.velocity=Vector3.zero;p.rb.position=new Vector3(p.walk.ax,0,p.walk.az);}
        redDistance=trip.StopLine(Progress+3.725f,0);
        Time.timeScale=1;Observe();PositionCamera(true);
    }
    void MoveTraffic(){
        foreach(var item in cars){
            var r=item.route;var p=r.At(item.at);var dir=r.Heading(item.at);
            float space=r.StopLine(item.at+2.38f,elapsed);
            void Check(Vector3 other){
                Vector3 diff=other-p;float z=Vector3.Dot(diff,dir);
                if(z>0&&z<45&&Mathf.Abs(Vector3.Dot(diff,Vector3.Cross(dir,Vector3.up)))<2.1f)space=Mathf.Min(space,z-5.4f);
            }
            Check(body.position);
            foreach(var q in cars)if(q!=item)Check(q.rb.position);
            float limit=item.speed*(r.LaneAt(item.at).express!=0?1.55f:1);
            for(float j=0;j<55;j+=2){
                float k=r.LaneAt(item.at+j).Bend;
                if(k>.001f)limit=Mathf.Min(limit,Mathf.Sqrt(2.5f/k+4*j));
            }
            float target=Mathf.Min(limit,Mathf.Sqrt(Mathf.Max(0,3.5f*(space-1))));
            if(item==leadTest&&elapsed<hardBrake)target=0;
            item.v=Mathf.MoveTowards(item.v,target,Dt*(target<item.v?6.4f:1.55f));
            item.at+=item.v*Dt;
            item.rb.MovePosition(r.At(item.at));item.rb.MoveRotation(Quaternion.LookRotation(r.Heading(item.at)));
        }
        foreach(var p in walkers){
            var w=p.walk;
            if(p.phase==0&&map.Light(w.signal,w.phase,elapsed)!=0)continue;
            Vector3 basePoint=new Vector3(w.ax,0,w.az),end=new Vector3(w.bx,0,w.bz);
            if(p.phase==0 && Vector3.Distance(body.position,(basePoint+end)*.5f)<19)continue;
            p.phase+=Dt*.125f;
            Vector3 at=Vector3.Lerp(basePoint,end,Mathf.PingPong(p.phase,1));
            p.velocity=(at-p.rb.position)/Dt;
            if(p.phase>=2){p.phase=0;p.velocity=Vector3.zero;}
            p.rb.MovePosition(at);
        }
    }
    public void Observe(){
        Vector3 f=body.rotation*Vector3.forward;f.y=0;f.Normalize();
        Vector3 rear=body.position-f*1.3775f;rear.y=0;
        Vector3 left=Vector3.Cross(f,Vector3.up);
        float front=Progress+3.725f;
        var delta=trip.At(Progress+6)-rear;
        float k=0,d=115;
        for(int j=0;j<115;j++){float b=trip.LaneAt(Progress+j).Bend;if(b>.001f){k=b;d=j;break;}}
        float space=trip.StopLine(front,elapsed)+1.5f,lead=0;
        foreach(var q in cars){
            float conflict=trip.CrossingRange(front,q.route,q.at,q.v,elapsed);
            if(conflict<space){space=conflict;lead=0;}
            if((q.rb.position-rear).sqrMagnitude>90*90)continue;
            Vector3 v=q.route.Heading(q.at)*q.v;
            // Range along the route to a tracked car, including crossing trajectories.
            for(float j=0;j<Mathf.Min(90,space+1.1f);j+=1.5f){
                Vector3 p=trip.At(front+j),tan=trip.Heading(front+j);
                float along=Vector3.Dot(v,tan);
                bool cross=Mathf.Abs(Vector3.Dot(q.route.Heading(q.at),tan))<.75f;
                float t=cross?Mathf.Min(3.6f,j/Mathf.Max(2,Speed)):0;
                Vector3 z=q.rb.position+v*t-p;
                if(z.sqrMagnitude<4.7f && Vector3.Dot(q.rb.position-rear,f)>1){
                    float candidate=Mathf.Max(.08f,j-1.1f);
                    if(candidate<space){space=candidate;lead=cross?0:Mathf.Max(0,along);}
                    break;
                }
            }
        }
        foreach(var ped in walkers){
            if((ped.rb.position-rear).sqrMagnitude>45*45)continue;
            for(float j=0;j<Mathf.Min(40,space);j++){
                Vector3 q=ped.rb.position+ped.velocity*Mathf.Min(2,j/Mathf.Max(2,Speed));
                if((q-trip.At(front+j)).sqrMagnitude<3){space=Mathf.Max(.1f,j-1);lead=0;break;}
            }
        }
        policy.Observe(Vector3.Dot(delta,f),Vector3.Dot(delta,left),Speed,trip.LaneAt(Progress).express==1?21:13.4f,1,d,k,space,lead,trip.Length-8-Progress);
    }
    void ReadCamera(){
        if(!rt){Finish("Camera requires graphics");return;}
        sensor.transform.SetPositionAndRotation(body.position+body.rotation*new Vector3(0,1.3f,.5225f),body.rotation);
        RenderTexture previous=RenderTexture.active;
        try{
            for(int i=0;i<2;i++){
                sensor.fieldOfView=i==0?82:18;
                sensor.Render();RenderTexture.active=rt;
                texture.ReadPixels(new Rect(0,0,256,128),0,0,false);
                Color32[] src=texture.GetPixels32();int j=i*6144;
                for(int y=0;y<32;y++)for(int x=0;x<64;x++){
                    int r=0,g=0,b=0;
                    for(int dy=0;dy<4;dy++)for(int dx=0;dx<4;dx++){
                        var pixel=src[(127-y*4-dy)*256+x*4+dx];r+=pixel.r;g+=pixel.g;b+=pixel.b;
                    }
                    rgb[j++]=(byte)(r/16);rgb[j++]=(byte)(g/16);rgb[j++]=(byte)(b/16);
                }
            }
        }finally{RenderTexture.active=previous;}
        cnn.Forward(rgb,Speed,trip.Turn(Progress+3.725f),out float angleCmd,out float gas);
        SetCommand(angleCmd,gas);
    }
    public void SetCommand(float s,float a){
        Steer=Mathf.Clamp(s,-.62f,.62f);Acceleration=Mathf.Clamp(a,-8,mode==Driver.Camera?3:2);
    }
    void FixedUpdate(){Advance();}
    public void Advance(){
        if(!initialized||paused||EndReason!=null)return;
        var rear=body.position-body.rotation*Vector3.forward*1.3775f;
        Progress=trip.Project(rear,Progress,out _);
        trip.Project(body.position,Progress+1.3775f,out float offset);Lateral=offset;
        float line=trip.StopLine(Progress+3.725f,elapsed);
        if(redDistance<1.2f&&line>20&&map.Light(trip.LaneAt(lastS+3.725f).signal,trip.LaneAt(lastS+3.725f).phase,elapsed)==2){
            Finish("Red light");return;
        }
        if(Mathf.Abs(Lateral)>1.75f){Finish("Lane exit");return;}
        if(Mathf.Abs(Progress-trip.Length+8)<2 && Speed<.35f){Finish("Arrived");return;}
        stall=Speed<.1f?stall+Dt:0;
        if(stall>45 || elapsed>540 || Progress>trip.Length-4){Finish("Incomplete");return;}
        if(trainer!=null)trainer.AddReward((Progress-lastS)*.015f-.0001f*Mathf.Abs(Lateral));
        lastS=Progress;redDistance=line;
        if(ticks%5==0){
            view.Signals(elapsed);Observe();
            if(mode==Driver.Route){policy.Forward(out float s,out float a);SetCommand(s,a);NeuralTicks++;}
            else if(mode==Driver.Camera){ReadCamera();NeuralTicks++;}
        }
        if(mode==Driver.Manual)SetCommand((Input.GetKey(KeyCode.LeftArrow)?1:0)*.48f-(Input.GetKey(KeyCode.RightArrow)?1:0)*.48f,
            Input.GetKey(KeyCode.DownArrow)?-6:Input.GetKey(KeyCode.UpArrow)?2:0);
        if(EndReason!=null)return;
        float brake=Mathf.Max(0,-Acceleration)*body.mass*.33f/4;
        for(int i=0;i<4;i++){
            tires[i].steerAngle=i<2?-Steer*Mathf.Rad2Deg:0;
            tires[i].motorTorque=Mathf.Max(0,Acceleration)*body.mass*.33f/4;
            tires[i].brakeTorque=brake;
        }
        MoveTraffic();ticks++;elapsed+=Dt;
    }
    public void Finish(string reason){
        if(EndReason!=null)return;
        EndReason=reason;
        body.linearVelocity=body.angularVelocity=Vector3.zero;body.collisionDetectionMode=CollisionDetectionMode.Discrete;body.isKinematic=true;
        if(trainer!=null){trainer.AddReward(reason=="Arrived"?4:-3);trainer.EndEpisode();}
    }
    void PositionCamera(bool snap){
        var b=body.transform;var off=angle==0?new Vector3(1.9f,3.5f,-8.6f):angle==1?new Vector3(0,1.32f,.74f):new Vector3(0,21,-14);
        Vector3 aim=b.TransformPoint(off);
        spectator.transform.position=snap||angle!=0?aim:Vector3.Lerp(spectator.transform.position,aim,1-Mathf.Exp(-9*Time.unscaledDeltaTime));
        spectator.transform.rotation=angle==1?b.rotation:Quaternion.LookRotation(b.TransformPoint(0,.9f,3)-spectator.transform.position);
        spectator.cullingMask=angle==1?~(1<<2):~0;spectator.fieldOfView=angle==0?45:58;
    }
    void LateUpdate(){
        if(!initialized)return;
        for(int i=0;i<4;i++){tires[i].GetWorldPose(out var p,out var rot);rims[i].SetPositionAndRotation(p,rot);}
        PositionCamera(false);
    }
    void Update(){
        if(trainer!=null)return;
        if(Input.GetKeyDown(KeyCode.R))ResetDrive();
        if(Input.GetKeyDown(KeyCode.C)){angle=(angle+1)%3;PositionCamera(true);}
        if(Input.GetKeyDown(KeyCode.Space))Pause();
        if(Input.GetKeyDown(KeyCode.M))Switch(mode==Driver.Manual?Driver.Route:Driver.Manual);
        if(Input.GetKeyDown(KeyCode.N))Switch(Driver.Route);
    }
    void Pause(){paused=!paused;Time.timeScale=paused?0:1;}
    void Panel(float x,float y,float width,float height){
        Color old=GUI.color;GUI.color=new Color(.05f,.067f,.09f,.92f);
        GUI.DrawTexture(new Rect(x,y,width,height),Texture2D.whiteTexture);GUI.color=old;
    }
    void Heat(float x,float y,float[] values,Color ink){
        float peak=.001f;foreach(float value in values)peak=Mathf.Max(peak,value);
        Color old=GUI.color;float step=272f/values.Length;
        for(int i=0;i<values.Length;i++){
            GUI.color=Color.Lerp(new Color(.18f,.21f,.25f),ink,values[i]/peak);
            GUI.DrawTexture(new Rect(x+i*step,y,step-1.5f,9),Texture2D.whiteTexture);
        }
        GUI.color=old;
    }
    void Network(float x,float y){
        if(mode==Driver.Manual)return;
        Panel(x,y,315,130);
        bool route=mode==Driver.Route;
        GUI.Label(new Rect(x+18,y+8,290,22),route?"ROUTE NET     /     2,618 weights + biases":"CAMERA CNN     /     174,972 weights + biases");
        GUI.Label(new Rect(x+18,y+32,290,22),route?"Steering   ·   24 hidden units":"First dense layer   ·   30 units");
        Heat(x+18,y+55,route?policy.lateral:cnn.h1,new Color(1,.54f,.31f));
        GUI.Label(new Rect(x+18,y+67,290,22),route?"Acceleration   ·   48 hidden units":"Second dense layer   ·   16 units");
        Heat(x+18,y+90,route?policy.longitudinal:cnn.h2,new Color(.44f,.84f,.97f));
        GUI.Label(new Rect(x+18,y+102,290,22),mixed?"Mixed control since restart":route?"Map geometry + traffic sensors":"Two cameras + speed + turn intent");
    }
    void OnGUI(){
        if(!initialized||trainer!=null)return;
        var old=GUI.matrix;
        float scale=Mathf.Min(Screen.width/1110f,Screen.height/620f);
        GUI.matrix=Matrix4x4.Scale(new Vector3(scale,scale,1));
        float w=Screen.width/scale,h=Screen.height/scale;
        Panel(18,18,690,82);
        GUI.Label(new Rect(36,27,645,22),$"ASTER    /    {mode.ToString().ToUpper()}      •      {Speed*3.6f:0} km/h       {Progress-10:0} / {trip.Length-18:0} m       {Lateral:+0.00;-0.00;0} m       {elapsed:0.0} s");
        string[] labels={"Route net","Camera CNN","Manual","View","Map",paused?"Resume":"Pause","Restart"};
        for(int i=0;i<labels.Length;i++)if(GUI.Button(new Rect(32+i*95,56,90,30),labels[i])){
            if(i<3)Switch((Driver)i);
            if(i==3){angle=(angle+1)%3;PositionCamera(true);}
            if(i==4)showMap=!showMap;if(i==5)Pause();if(i==6)ResetDrive();
        }
        if(showMap){
            float x=w-335;
            Panel(x,18,315,419);GUI.Label(new Rect(x+18,31,250,22),"CITY ROUTE     /     32 destinations");
            Vector2 Point(Vector3 v)=>new Vector2(x+42+(v.x+180)*.39f,68+(420-v.z)*.39f);
            Color oldColor=GUI.color;
            foreach(var l in map.lanes){
                if(l.connector!=0&&l.length<18)continue;
                GUI.color=new Color(.45f,.53f,.6f);
                for(float d=0;d<l.length;d+=4){Vector2 pos=Point(l.At(d));GUI.DrawTexture(new Rect(pos.x,pos.y,2,2),Texture2D.whiteTexture);}
            }
            GUI.color=new Color(.3f,.84f,.96f);
            for(float d=Progress;d<trip.Length-8;d+=4){Vector2 pos=Point(trip.At(d));GUI.DrawTexture(new Rect(pos.x,pos.y,3,3),Texture2D.whiteTexture);}
            GUI.color=oldColor;
            var marks=editing?edit:stops;
            for(int i=0;i<map.nodes.Length;i++){
                if(i==0||i==5||i==30||i==35)continue;
                Vector2 pos=Point(map.nodes[i].At);int index=marks.IndexOf(i);
                if(GUI.Button(new Rect(pos.x-11,pos.y-11,22,22),index<0?"·":(index+1).ToString())){
                    if(!editing){editing=true;edit.Clear();}
                    if(edit.Count<12 && (edit.Count==0||edit[edit.Count-1]!=i))edit.Add(i);
                }
            }
            var ego=Point(body.position);GUI.color=new Color(1,.46f,.18f);
            GUI.DrawTexture(new Rect(ego.x-5,ego.y-5,10,10),Texture2D.whiteTexture);GUI.color=oldColor;
            GUI.Label(new Rect(x+20,327,287,24),editing?"Draft stops   "+string.Join("  ",edit):"Select junctions to plan a new trip");
            if(GUI.Button(new Rect(x+15,356,75,30),"Undo")&&edit.Count>0)edit.RemoveAt(edit.Count-1);
            if(GUI.Button(new Rect(x+96,356,75,30),"Loop")){edit.Clear();edit.AddRange(loop);editing=true;}
            if(GUI.Button(new Rect(x+177,356,123,30),"Drive route")&&edit.Count>0){
                stops.Clear();stops.AddRange(edit);editing=false;edit.Clear();ResetDrive();
            }
            GUI.Label(new Rect(x+19,399,270,24),"No expert fallback   /   Stop on failure");
        }
        Network(w-335,showMap?448:18);
        Panel(18,h-106,690,88);
        GUI.Label(new Rect(32,h-98,660,24),$"Steer   {Steer*57.2958f:+0.0;-0.0;0}°        Acceleration   {Acceleration:+0.00;-0.00;0} m/s²        Neural calls   {NeuralTicks}        {EndReason}");
        if(GUI.Button(new Rect(31,h-63,132,32),"Offset start")){ResetDrive();body.position-=body.transform.right*1.15f;body.rotation=Quaternion.Euler(0,-5,0)*body.rotation;}
        if(GUI.Button(new Rect(173,h-63,134,32),"Brake ahead")){
            float closest=80;leadTest=null;
            foreach(var car in cars){var pos=body.transform.InverseTransformPoint(car.rb.position);if(pos.z>5&&pos.z<closest&&Mathf.Abs(pos.x)<2){closest=pos.z;leadTest=car;}}
            if(leadTest!=null)hardBrake=elapsed+3;
            else{noticeUntil=Time.unscaledTime+2;notice="No car ahead in this lane";}
        }
        GUI.Label(new Rect(324,h-59,370,26),Time.unscaledTime<noticeUntil?notice:elapsed<hardBrake?"Lead car braking":"M manual   /   N neural   /   C camera   /   R reset");
        GUI.matrix=old;
    }
    void OnDestroy(){
        if(rt){rt.Release();if(Application.isPlaying)Destroy(rt);else DestroyImmediate(rt);}
        if(texture){if(Application.isPlaying)Destroy(texture);else DestroyImmediate(texture);}
        Time.timeScale=1;
    }
}
}
