using Unity.MLAgents;
using Unity.MLAgents.Actuators;
using Unity.MLAgents.Sensors;

namespace Aster {
    // Enabled only for --aster-train. Normal play runs the fixed networks directly.
    public sealed class AsterAgent : Agent {
        public AsterDrive drive;
        public override void OnEpisodeBegin(){if(drive) drive.ResetDrive();}
        public override void CollectObservations(VectorSensor sensor){
            drive.Observe();foreach(float value in drive.policy.inputs)sensor.AddObservation(value);
        }
        public override void OnActionReceived(ActionBuffers actions){
            var a=actions.ContinuousActions;drive.SetCommand(a[0]*.62f,a[1]*(a[1]<0?8:2));
        }
        public override void Heuristic(in ActionBuffers actions){
            drive.policy.Forward(out float steer,out float accel);
            var a=actions.ContinuousActions;a[0]=steer/.62f;a[1]=accel/(accel<0?8:2);
        }
    }
}
