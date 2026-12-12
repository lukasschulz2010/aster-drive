using UnityEngine;
namespace Aster {
public sealed class Contact : MonoBehaviour {
    public AsterDrive owner;
    void OnCollisionEnter(Collision c){if(c.collider!=owner.Ground)owner.Finish("Collision");}
}
}
