using System;
using System.IO;
using System.Collections.Generic;
using System.Web.Script.Serialization;
using UnityEngine;
using Aster;

// Offline check of the actual Unity route and control code. This lightweight bicycle
// model tests units and orientation. It does not exercise PhysX, contacts or traffic.
class RouteCheck {
    static void Require(bool ok,string why){ if(!ok) throw new Exception(why); }
    static void Main(){
        const string dir="unity/Aster/Assets/Resources/";
        var map=new JavaScriptSerializer().Deserialize<Metro>(File.ReadAllText(dir+"Metro.json"));
        var net=new DrivePolicy(File.ReadAllBytes(dir+"Policy.bytes"));
        Require(map.lanes.Length==280 && map.traffic.Length==42,"map truncated");
        foreach(var lane in map.lanes){
            Require(lane.length>0 && lane.xyz.Length%3==0,"invalid lane data");
            foreach(int id in lane.next)Require(Vector3.Distance(lane.At(lane.length),map.lanes[id].At(0))<.02f,"broken connection");
        }
        int guarded=0;
        foreach(var id in new int[]{14,20,23,32,26,22}){
            var path=map.Plan(map.start,new[]{id});
            for(int i=1;i<path.ids.Length;i++){
                var lane=map.lanes[path.ids[i]];
                if(lane.connector==0 || lane.conflicts.Length==0)continue;
                var other=new Route(map,new[]{lane.conflicts[0]});
                Require(path.CrossingRange(path.starts[i]-4,other,1,1,0)<6,"missing occupied junction");
                guarded++;
            }
        }
        Require(guarded>0,"junction conflict data absent");
        Console.WriteLine("Detected {0} occupied crossing probes",guarded);
        int count=0;
        for(int i=0;i<map.nodes.Length;i++){
            if(i==0||i==5||i==30||i==35) continue;
            var path=map.Plan(map.start,new[]{i});
            Require(path.LaneAt(path.Length-1).node==i,"invalid destination");
            count++;
        }
        var trip=map.Plan(map.start,new[]{14,20,23,32,26,22});
        Console.WriteLine("C# city graph: {0} destinations, {1} lanes, {2} traffic plans, six-stop route {3:F2} m",count,map.lanes.Length,map.traffic.Length,trip.Length-18);
        foreach(float initial in new[]{0f,1.15f,-1.15f}){
            float at=10, v=0, heading=initial*.075f,peak=0;
            var p=trip.At(at)+Vector3.forward*initial;
            for(int i=0;i<3600;i++){
                at=trip.Project(p,at,out float lat);
                peak=Math.Max(peak,Math.Abs(lat));
                Require(Math.Abs(lat)<1.75f,"left lane");
                float remaining=trip.Length-8-at;
                if(Math.Abs(remaining)<2 && v<.35f)break;
                var f=new Vector3((float)Math.Cos(heading),0,(float)Math.Sin(heading));
                var delta=trip.At(at+6)-p;
                float k=0,dist=115;
                for(int j=0;j<115;j++){float bend=trip.LaneAt(at+j).Bend;if(bend>.001f){k=bend;dist=j;break;}}
                net.Observe(Vector3.Dot(delta,f),Vector3.Dot(delta,Vector3.Cross(f,Vector3.up)),v,trip.LaneAt(at).express==1?21:13.4f,1,dist,k,90,0,remaining);
                net.Forward(out float s,out float a);
                for(int sub=0;sub<5;sub++){
                    v=Math.Max(0,v+.02f*a);
                    heading+=.02f*v*(float)Math.Tan(s)/2.875f;
                    p+=new Vector3((float)Math.Cos(heading),0,(float)Math.Sin(heading))*(v*.02f);
                }
            }
            Console.WriteLine("Kinematic check only, start offset {0} m, furthest lateral {1:F3} m, goal distance {2:F2} m, speed {3:F2} m/s",initial,peak,trip.Length-8-at,v);
            Require(Math.Abs(trip.Length-8-at)<2 && v<.35f,"did not arrive");
        }
    }
}
