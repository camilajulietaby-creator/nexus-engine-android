using Nexus;

/// <summary>Moves a rigidbody with WASD / arrows / the virtual joystick and jumps with Space (keyboard or touch button mapped to "Jump").</summary>
public class PlayerController : NexusBehaviour
{
    public float moveForce = 30f;
    public float jumpImpulse = 6f;
    bool grounded;

    public override void OnFixedUpdate()
    {
        float x = Input.GetAxis("Horizontal"), z = Input.GetAxis("Vertical");
        if (x != 0 || z != 0) Physics.AddForce(gameObject, new Vector3(x, 0, -z) * moveForce);
    }
    public override void OnUpdate()
    {
        if (grounded && Input.GetKeyDown(KeyCode.Space)) Physics.AddForce(gameObject, Vector3.up * jumpImpulse, ForceMode.Impulse);
    }
    public override void OnCollisionEnter(Collision c) { if (c.normal.y > 0.5f) grounded = true; }
    public override void OnCollisionExit(Collision c) { grounded = false; }
}
