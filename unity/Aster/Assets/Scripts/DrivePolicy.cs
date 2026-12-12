using System;

namespace Aster {
    // The policy has no Unity dependencies. The simulator and standalone validation
    // feed it the same observations and little-endian float tensors.
    public sealed class DrivePolicy {
        public readonly float[] inputs = new float[12];
        public readonly float[] lateral = new float[24], longitudinal = new float[48];
        readonly float[] w, a = new float[16], b = new float[32];
        public DrivePolicy(byte[] data) { w = Decode(data,2618); }
        public static float[] Decode(byte[] bytes,int n) {
            if(bytes.Length!=n*4 || !BitConverter.IsLittleEndian) throw new ArgumentException("Incompatible policy data");
            var dst=new float[n];Buffer.BlockCopy(bytes,0,dst,0,bytes.Length);
            foreach(float v in dst) if(float.IsInfinity(v)||float.IsNaN(v))throw new ArgumentException("Invalid policy");
            return dst;
        }
        public void Observe(float forward,float left,float v,float limit,float grip,float bendDistance,
                            float curvature,float gap,float lead,float destination) {
            if(gap>=90){gap=90;lead=0;}
            inputs[0]=forward/6;inputs[1]=left/6;
            inputs[2]=v/20;inputs[3]=limit/20;inputs[4]=grip;
            inputs[5]=(float)Math.Sqrt(bendDistance/115);inputs[6]=(float)Math.Sqrt(4*Math.Abs(curvature));
            inputs[7]=(float)Math.Sqrt(Math.Max(gap,0)/90);
            inputs[8]=lead/20;inputs[9]=(float)Math.Sqrt(Math.Max(0,Math.Min(90,destination))/90);
            inputs[10]=(v-lead)/20;inputs[11]=v*v/400;
        }
        public void Forward(out float steer,out float accel) {
            int p=0;
            Layer(w,ref p,inputs,0,2,lateral);
            Layer(w,ref p,lateral,0,24,a);
            steer=Output(ref p,a,-.62f,.62f);
            Layer(w,ref p,inputs,2,10,longitudinal);
            Layer(w,ref p,longitudinal,0,48,b);
            accel=Output(ref p,b,-8,2);
        }
        float Output(ref int start,float[] x,float min,float max) {
            float sum=w[start+x.Length];
            for(int i=0;i<x.Length;i++)sum+=w[start++]*x[i];
            start++;return Math.Min(max,Math.Max(min,sum));
        }
        public static void Layer(float[] weights,ref int start,float[] x,int offset,int n,float[] y,bool relu=true) {
            int size=y.Length;
            for(int j=0;j<size;j++){
                float sum=weights[start+n*size+j];
                for(int i=0;i<n;i++)sum+=x[offset+i]*weights[start+i*size+j];
                y[j]=relu?Math.Max(0,sum):sum;
            }
            start+=(n+1)*size;
        }
    }

    // Full DAgger4 camera checkpoint. NHWC, 5x5 stride two, two-pixel zero padding.
    public sealed class CameraPolicy {
        readonly float[] weights, frame=new float[12288], flatten=new float[1028];
        readonly float[][] conv={new float[32*32*24],new float[16*16*36],new float[8*8*48],new float[4*4*64]};
        readonly int[] filters={24,36,48,64};
        public readonly float[] h1=new float[30], h2=new float[16], command=new float[2];
        public CameraPolicy(byte[] data){weights=DrivePolicy.Decode(data,174972);}
        public void Forward(byte[] rgb,float speed,int turn,out float steer,out float accel) {
            for(int i=0;i<frame.Length;i++)frame[i]=rgb[i]/127.5f-1f;
            var src=frame; int dim=64,channels=3,offset=0;
            for(int l=0;l<4;l++){
                int outW=dim/2,n=filters[l],bias=offset+25*channels*n;
                float[] dst=conv[l];
                for(int y=0;y<outW;y++)for(int x=0;x<outW;x++){
                    int pos=(y*outW+x)*n;
                    Array.Clear(dst,pos,n);
                    for(int dy=0;dy<5;dy++){
                        int py=2*y+dy-2;if(py<0||py>=dim)continue;
                        for(int dx=0;dx<5;dx++){
                            int px=2*x+dx-2;if(px<0||px>=dim)continue;
                            int inp=(py*dim+px)*channels,k=offset+(dy*5+dx)*channels*n;
                            for(int c=0;c<channels;c++,k+=n){
                                float val=src[inp+c];if(val==0)continue;
                                for(int f=0;f<n;f++)dst[pos+f]+=val*weights[k+f];
                            }
                        }
                    }
                    for(int f=0;f<n;f++)dst[pos+f]=Math.Max(0,dst[pos+f]+weights[bias+f]);
                }
                src=dst;offset=bias+n;dim=outW;channels=n;
            }
            Array.Copy(src,flatten,1024);flatten[1024]=speed/13.4f;
            for(int k=0;k<3;k++)flatten[1025+k]=turn==k?1:0;
            DrivePolicy.Layer(weights,ref offset,flatten,0,1028,h1);
            DrivePolicy.Layer(weights,ref offset,h1,0,30,h2);
            DrivePolicy.Layer(weights,ref offset,h2,0,16,command,false);
            steer=Math.Max(-.62f,Math.Min(.62f,command[0]*.5f));
            accel=Math.Max(-8,Math.Min(3,command[1]*4));
        }
    }
}
