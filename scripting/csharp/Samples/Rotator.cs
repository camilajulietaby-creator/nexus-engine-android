using Nexus;

/// <summary>Spins the object around Y. "speed" is editable in the Inspector (slider 0..720).</summary>
public class Rotator : NexusBehaviour
{
    [Range(0, 720), Tooltip("Degrees per second")] public float speed = 90f;
    public Vector3 axis = Vector3.up;

    public override void OnStart() { Debug.Log($"{gameObject.name} starts rotating at {speed} deg/s"); }
    public override void OnUpdate() { transform.Rotate(axis.x * speed * Time.deltaTime, axis.y * speed * Time.deltaTime, axis.z * speed * Time.deltaTime); }
}
