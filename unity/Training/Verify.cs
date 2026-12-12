using Aster;
using System;
using System.IO;
class Verify {
    static void Main(){
        const string root="unity/Aster/Assets/Resources/";
        var neural=new DrivePolicy(File.ReadAllBytes(root+"Policy.bytes"));
        var camera=new CameraPolicy(File.ReadAllBytes(root+"Camera.bytes"));
        double a=0,b=0;int n=0;
        using(var file=new BinaryReader(File.OpenRead("build-dev/verify.bytes"))){
            while(file.BaseStream.Position<file.BaseStream.Length){
                float speed=file.ReadSingle();int turn=(int)file.ReadSingle();
                float steer=file.ReadSingle(),pedal=file.ReadSingle();
                for(int i=0;i<12;i++)neural.inputs[i]=file.ReadSingle();
                neural.Forward(out float s,out float p);
                a=Math.Max(a,Math.Max(Math.Abs(s*180/Math.PI-file.ReadSingle()),Math.Abs(p-file.ReadSingle())));
                camera.Forward(file.ReadBytes(12288),speed,turn,out s,out p);
                b=Math.Max(b,Math.Max(Math.Abs(s*180/Math.PI-steer),Math.Abs(p-pedal)));
                n++;
            }
        }
        Console.WriteLine("Verified {0} cross-runtime observations. Max absolute deltas (degrees or m/s^2), route {1:G4}, camera {2:G4}",n,a,b);
        if(n!=14||!(a<.0001&&b<.003))Environment.Exit(1);
    }
}
