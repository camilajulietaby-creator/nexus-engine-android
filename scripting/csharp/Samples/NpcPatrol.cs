using Nexus;

// Sample NPC: walks between two points using the NavMesh and plays a footstep sound when it arrives.
// Requires a NavAgent component on the same object (and an AudioSource for the Inspector-assigned clip).
public class NpcPatrol : NexusBehaviour
{
    public Vector3 pointA = new Vector3(-5, 0, 0);
    public Vector3 pointB = new Vector3(5, 0, 0);
    bool toB = true;

    public override void OnStart() { Navigation.SetDestination(gameObject, pointB); }

    public override void OnUpdate()
    {
        var st = Navigation.GetStatus(gameObject);
        if (st == NavStatus.Arrived || st == NavStatus.Failed)
        {
            toB = !toB;
            Navigation.SetDestination(gameObject, toB ? pointB : pointA);
            Audio.Play(gameObject);
        }
    }
}
