using System;
using System.Collections.Generic;
using UnityEngine;

namespace Aster {
[Serializable] public sealed class Node {
    public float x,z;
    public Vector3 At => new Vector3(x,0,z);
}
[Serializable] public sealed class Block { public float x,z,w,d,h; public int rgb; }
[Serializable] public sealed class Crossing { public float ax,az,bx,bz; public int signal,phase; }
[Serializable] public sealed class VehiclePlan { public float s,cruise; public int rgb; public int[] path; }
[Serializable] public sealed class Lane {
    public int node,connector,express,turn,signal,phase;
    public float length;
    public int[] next,conflicts;
    public float[] xyz;
    public Vector3 At(float d){
        float f=Mathf.Clamp01(d/length)*(xyz.Length/3-1);
        int i=Math.Min((int)f,xyz.Length/3-2),j=3*i;
        return new Vector3(Mathf.Lerp(xyz[j],xyz[j+3],f-i),0,Mathf.Lerp(xyz[j+1],xyz[j+4],f-i));
    }
    public float Bend => Mathf.Abs(xyz[2]);
}
[Serializable] public sealed class Metro {
    public int start;
    public Node[] nodes;
    public Lane[] lanes;
    public Block[] buildings;
    public Crossing[] walks;
    public VehiclePlan[] traffic;
    public float[] offsets;
    public int Light(int signal,int phase,float t){
        if(signal<0)return 0;
        float a=(t+offsets[signal]+phase*19)%38;
        return a<15?0:a<18?1:2;
    }
    public bool Go(int id,float t){var l=lanes[id];return Light(l.signal,l.phase,t)==0;}
    // Shortest legal directed lane sequence. The end lane fixes the next departure direction.
    public Route Plan(int first,IList<int> stops){
        var path=new List<int>{first};
        int n=lanes.Length;
        foreach(int stop in stops){
            float[] time=new float[n];int[] prev=new int[n];bool[] visited=new bool[n];
            for(int i=0;i<n;i++)time[i]=float.PositiveInfinity;
            int from=path[path.Count-1];time[from]=0;
            for(;;){
                int j=-1;float best=float.PositiveInfinity;
                for(int i=0;i<n;i++)if(!visited[i] && time[i]<best){best=time[i];j=i;}
                if(j<0)throw new InvalidOperationException("Unreachable junction");
                visited[j]=true;Lane l=lanes[j];
                if(l.node==stop && l.connector==0){
                    var suffix=new List<int>();while(j!=from){suffix.Add(j);j=prev[j];}
                    suffix.Reverse();path.AddRange(suffix);break;
                }
                foreach(int k in l.next){
                    Lane q=lanes[k];
                    float cost=best+q.length/(q.express==1?21:11)+(q.signal>=0?4:0)+(q.connector!=0&&q.turn!=1&&q.express==0?3:0);
                    if(cost<time[k]){time[k]=cost;prev[k]=j;}
                }
            }
        }
        return new Route(this,path.ToArray());
    }
}
public sealed class Route {
    public readonly Metro map;
    public readonly int[] ids;public readonly float[] starts;
    public float Length=>starts[ids.Length];
    public Route(Metro map,int[] lanes){
        this.map=map;ids=lanes;starts=new float[ids.Length+1];
        for(int i=0;i<ids.Length;i++)starts[i+1]=starts[i]+map.lanes[ids[i]].length;
    }
    public int Index(float d){
        int lo=0,hi=ids.Length;
        while(lo+1<hi){int mid=(lo+hi)/2;if(d>=starts[mid])lo=mid;else hi=mid;}
        return lo;
    }
    public Lane LaneAt(float d)=>map.lanes[ids[Index(d)]];
    public Vector3 At(float d){int k=Index(d);return map.lanes[ids[k]].At(d-starts[k]);}
    public Vector3 Heading(float d)=>(At(d+.2f)-At(d-.2f)).normalized;
    public float Project(Vector3 p,float guess,out float lateral){
        p.y=0;float nearest=float.PositiveInfinity,at=guess;
        for(float d=Mathf.Max(0,guess-4);d<Mathf.Min(guess+8,Length);d+=.25f){
            float delta=(p-At(d)).sqrMagnitude;
            if(delta<nearest){nearest=delta;at=d;}
        }
        at=Mathf.Clamp(at+Vector3.Dot(p-At(at),Heading(at)),0,Length);
        lateral=Vector3.Dot(p-At(at),Vector3.Cross(Heading(at),Vector3.up));
        return at;
    }
    public int Turn(float d){
        for(int i=Index(d);i<ids.Length;i++)if(map.lanes[ids[i]].connector==1)return map.lanes[ids[i]].turn;
        return 1;
    }
    // Estimate occupied junction range from current lane occupancy, turn plans
    // and relative timing. This is a simulated sensor, shared with the route net.
    public float CrossingRange(float front,Route other,float at,float speed,float time){
        int i=Index(front),j=other.Index(at);
        float line=starts[i+1]-front;
        if(i+1>=ids.Length || map.lanes[ids[i]].connector!=0 || line>55)return 999;
        var move=map.lanes[ids[i+1]];
        if(move.conflicts==null || move.conflicts.Length==0)return 999;
        bool Overlap(int id)=>Array.IndexOf(move.conflicts,id)>=0;
        if(Overlap(other.ids[j]) || (j>0 && at-other.starts[j]<2.5f && Overlap(other.ids[j-1])))return line+1.35f;
        if(j+1>=other.ids.Length || map.lanes[other.ids[j]].connector!=0 || !Overlap(other.ids[j+1]))return 999;
        float gap=other.starts[j+1]-at-2.3475f;
        bool coming=speed>.3f || (gap<4 && move.turn==0 && map.lanes[other.ids[j+1]].turn!=0);
        return coming && map.Go(other.ids[j],time) && gap/Mathf.Max(speed,1.6f)<5.3f?line+1.35f:999;
    }
    public float StopLine(float d,float t){
        for(int i=Index(d);i<ids.Length && starts[i+1]-d<=60;i++)
            if(!map.Go(ids[i],t))return starts[i+1]-d;
        return 999;
    }
}
}
