using System;
using UnityEngine;
using UnityEngine.Rendering;
using System.Collections.Generic;
using System.IO;

namespace Aster {
public sealed class CityView {
    readonly Dictionary<int,Material> palette=new Dictionary<int,Material>();
    readonly Dictionary<int,List<CombineInstance>> buckets=new Dictionary<int,List<CombineInstance>>();
    readonly List<(Lane lane,Renderer lens)> lamps=new List<(Lane,Renderer)>();
    public BoxCollider Ground {get;private set;}
    readonly Metro map;
    readonly Mesh cube;
    readonly Transform root;
    public CityView(Metro city,Transform root){
        map=city;this.root=root;
        var temp=GameObject.CreatePrimitive(PrimitiveType.Cube);
        cube=temp.GetComponent<MeshFilter>().sharedMesh;
        temp.SetActive(false);if(Application.isPlaying)UnityEngine.Object.Destroy(temp);else UnityEngine.Object.DestroyImmediate(temp);
    }
    static Color Ink(int rgb)=>new Color32((byte)(rgb>>16),(byte)(rgb>>8),(byte)rgb,255);
    Material Mat(int color){
        if(palette.TryGetValue(color,out var m))return m;
        m=new Material(Shader.Find("Standard")){color=Ink(color)};
        m.SetFloat("_Glossiness",color==0xf9480f?.83f:.3f);
        m.SetFloat("_Metallic",color==0xf9480f?.48f:0);
        if(color==0x34ff92||color==0xff381e||color==0xffb533){
            m.EnableKeyword("_EMISSION");m.SetColor("_EmissionColor",m.color*1.65f);
        }
        palette[color]=m;return m;
    }
    GameObject Piece(Transform parent,string name,Mesh mesh,Material mat){
        var o=new GameObject(name);o.transform.SetParent(parent,false);
        o.AddComponent<MeshFilter>().sharedMesh=mesh;
        o.AddComponent<MeshRenderer>().sharedMaterial=mat;
        return o;
    }
    void Block(Vector3 p,Vector3 size,int color,Quaternion q=default){
        if(q==default)q=Quaternion.identity;
        if(!buckets.TryGetValue(color,out var list))buckets[color]=list=new List<CombineInstance>();
        list.Add(new CombineInstance{mesh=cube,transform=Matrix4x4.TRS(p,q,size)});
    }
    public Transform Box(Transform parent,string name,Vector3 p,Vector3 size,int color){
        var t=Piece(parent,name,cube,Mat(color)).transform;
        t.localPosition=p;t.localScale=size;return t;
    }
    public void Build(){
        var sun=new GameObject("Sun").AddComponent<Light>();sun.type=LightType.Directional;
        sun.color=new Color(1,.93f,.82f);sun.intensity=1.15f;sun.shadows=LightShadows.Soft;
        sun.transform.rotation=Quaternion.Euler(44,136,0);
        RenderSettings.sun=sun;
        RenderSettings.ambientMode=AmbientMode.Trilight;
        RenderSettings.ambientSkyColor=new Color(.63f,.72f,.83f);
        RenderSettings.ambientEquatorColor=new Color(.49f,.52f,.58f);
        RenderSettings.ambientGroundColor=new Color(.27f,.27f,.29f);
        RenderSettings.fog=true;RenderSettings.fogDensity=.0034f;RenderSettings.fogColor=new Color(.73f,.81f,.89f);
        QualitySettings.shadowDistance=95;QualitySettings.antiAliasing=4;
        var ground=Ground=root.gameObject.AddComponent<BoxCollider>();ground.center=new Vector3(120,-.25f,120);ground.size=new Vector3(1600,.5f,1600);
        Block(new Vector3(120,-.21f,120),new Vector3(1600,.34f,1600),0x668462);
        // Render sampled lane splines rather than chord shortcuts across corners.
        foreach(var l in map.lanes){
            float step=l.connector==0?l.length:1.6f;
            for(float s=0;s<l.length-.001f;s+=step){
                Vector3 a=l.At(s),b=l.At(s+step),t=(b-a).normalized;
                if(t.sqrMagnitude<.5f)continue;
                var q=Quaternion.LookRotation(t);
                Vector3 h=(a+b)/2,r=Vector3.Cross(Vector3.up,t);
                float d=(a-b).magnitude;
                Block(h-Vector3.up*.053f,new Vector3(3.57f,.1f,d+.22f),0x414750,q);
                if(l.connector==0||l.express==1&&l.length>20){
                    Block(h-r*1.65f,new Vector3(.091f,.012f,d),0xe6ba64,q);
                    Block(h+r*1.55f,new Vector3(.1f,.014f,d),0xe3e1d8,q);
                    if(l.express==1){
                        Block(h+r*2.46f-Vector3.up*.055f,new Vector3(1.5f,.1f,d),0x414750,q);
                        Block(h+r*3.18f+Vector3.up*.61f,new Vector3(.13f,.24f,d+.2f),0xabb0b4,q);
                    }else Block(h+r*3.17f+Vector3.up*.045f,new Vector3(2.87f,.09f,d),0xb6b2aa,q);
                }
            }
            if(l.signal<0)continue;
            Vector3 end=l.At(l.length),fwd=(end-l.At(l.length-1)).normalized,side=Vector3.Cross(Vector3.up,fwd);
            var rot=Quaternion.LookRotation(fwd);
            Block(end+side*2.65f+Vector3.up*2.55f,new Vector3(.13f,5.1f,.13f),0x39424a);
            Block(end+side*1.29f+Vector3.up*5,new Vector3(2.85f,.14f,.14f),0x39424a,rot);
            Block(end+Vector3.up*4.48f,new Vector3(.66f,.96f,.48f),0x20262b,rot);
            var lens=Box(root,"Traffic signal",end+Vector3.up*4.48f-fwd*.26f,new Vector3(.41f,.46f,.065f),0xff381e);
            lens.rotation=rot;lamps.Add((l,lens.GetComponent<Renderer>()));
            Block(end-fwd*.4f+Vector3.up*.012f,new Vector3(3.4f,.02f,.31f),0xf1eee0,rot);
            for(int i=-2;i<=2;i++)Block(end+side*(i*.69f)+fwd*1.16f+Vector3.up*.01f,new Vector3(.37f,.02f,1.45f),0xdedcd1,rot);
        }
        foreach(var n in map.nodes){
            if(n.x==-180&&n.z==80 || (n.x==-180||n.x==420)&&(n.z==-180||n.z==420))continue;
            Block(n.At-Vector3.up*.065f,new Vector3(12,.1f,12),0x414750);
        }
        foreach(var b in map.buildings){
            var c=new Vector3(b.x,b.h*.5f,b.z);var size=new Vector3(b.w,b.h,b.d);
            Block(c,size,b.rgb);
            var box=root.gameObject.AddComponent<BoxCollider>();box.center=c;box.size=size;
            Block(c+Vector3.up*b.h*.5f,new Vector3(b.w+.4f,.42f,b.d+.4f),0xd8d6ce);
            Block(c+Vector3.up*(b.h*.5f+1),new Vector3(b.w*.32f,2,b.d*.46f),0x897f77);
            for(float y=1.78f;y<b.h-1;y+=3.28f){
                Block(new Vector3(b.x,y,b.z),new Vector3(b.w+.08f,1.65f,b.d-.87f),0x3e5967);
                Block(new Vector3(b.x,y,b.z),new Vector3(b.w-.87f,1.65f,b.d+.08f),0x3e5967);
            }
            for(int i=-2;i<=2;i++){
                Block(c+Vector3.right*(b.w*i*.18f),new Vector3(.23f,b.h,b.d+.16f),b.rgb);
                Block(c+Vector3.forward*(b.d*i*.18f),new Vector3(b.w+.16f,b.h,.23f),b.rgb);
            }
        }
        var rng=new System.Random(123);
        for(int i=0;i<95;i++){
            float x=i<35?28+40*(float)rng.NextDouble():305+40*(float)rng.NextDouble();
            float z=i<35?169+57*(float)rng.NextDouble():-100+420*(float)rng.NextDouble();
            if(Mathf.Abs(z-160)<10)continue;
            Block(new Vector3(x,2,z),new Vector3(.36f,4,.36f),0x695343);
            Block(new Vector3(x,4.8f,z),new Vector3(3,4.2f,3),i%2==0?0x467951:0x5b8857,Quaternion.Euler(0,i*43,0));
        }
        foreach(var item in buckets){
            var mesh=new Mesh{indexFormat=IndexFormat.UInt32};
            mesh.CombineMeshes(item.Value.ToArray());Piece(root,"District",mesh,Mat(item.Key));
        }
        buckets.Clear();Signals(0);
    }
    public void Signals(float time){
        foreach(var lamp in lamps){
            int phase=map.Light(lamp.lane.signal,lamp.lane.phase,time);
            lamp.lens.sharedMaterial=Mat(phase==0?0x34ff92:phase==1?0xffb533:0xff381e);
        }
    }
    public Transform[] Coupe(Transform body){
        var wheels=new Transform[4];int[] colors={0xf9480f,0x152e40,0x161c22,0xff381e,0xbac5ce,0xe9f9ff,0xffb533,0x121315};
        using(var f=new BinaryReader(new MemoryStream(Resources.Load<TextAsset>("Coupe").bytes))){
            for(int k=0;k<5;k++){
                Transform anchor=body;
                if(k!=0){anchor=new GameObject("Wheel "+k).transform;anchor.SetParent(body,false);wheels[k-1]=anchor;}
                int parts=f.ReadInt32();
                for(int p=0;p<parts;p++){
                    int paint=f.ReadInt32(),n=f.ReadInt32(),count=f.ReadInt32();
                    Vector3[] v=new Vector3[n],normals=new Vector3[n];int[] tris=new int[count];
                    for(int j=0;j<n;j++){
                        v[j]=new Vector3(f.ReadSingle(),f.ReadSingle(),f.ReadSingle());
                        normals[j]=new Vector3(f.ReadSingle(),f.ReadSingle(),f.ReadSingle());
                    }
                    for(int j=0;j<count;j++)tris[j]=f.ReadUInt16();
                    var mesh=new Mesh{vertices=v,normals=normals,triangles=tris};mesh.RecalculateBounds();
                    Piece(anchor,"Coupe",mesh,Mat(colors[paint]));
                }
            }
        }
        return wheels;
    }
}
}
