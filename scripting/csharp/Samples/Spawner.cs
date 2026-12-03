using Nexus;

/// <summary>Instantiates copies of a template object every "interval" seconds and removes them after "lifetime". Drag the template onto the field in the Inspector.</summary>
public class Spawner : NexusBehaviour
{
    public GameObject template;
    public float interval = 1f;
    public float lifetime = 3f;
    float timer;

    public override void OnUpdate()
    {
        if (!template) return;                                  // null, destroyed or invalid: nothing to copy
        timer += Time.deltaTime;
        if (timer < interval) return; timer = 0;
        var copy = GameObject.Instantiate(template);
        if (copy == null) return;
        copy.transform.position = transform.position;
        Physics.AddForce(copy, new Vector3(0, 4, 0), ForceMode.Impulse);
        copy.GetScript<Lifetime>()?.Arm(lifetime);
    }
}

public class Lifetime : NexusBehaviour
{
    float left = -1;
    public void Arm(float seconds) { left = seconds; }
    public override void OnUpdate() { if (left < 0) return; left -= Time.deltaTime; if (left <= 0) GameObject.Destroy(gameObject); }
}
