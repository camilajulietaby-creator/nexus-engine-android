using Nexus;

/// <summary>Collision / trigger events: counts what enters the zone and lights up when occupied. Saves the best count with Save.</summary>
public class TriggerZone : NexusBehaviour
{
    public Color occupied = new Color(1, .3f, .2f);
    int inside;

    public override void OnTriggerEnter(GameObject other)
    {
        inside++;
        Debug.Log($"{other.name} entered {gameObject.name} ({inside} inside)");
        if (inside > Save.GetInt("best", 0)) { Save.SetInt("best", inside); Save.Flush(); }
        if (gameObject.light != null) gameObject.light.color = occupied;
    }
    public override void OnTriggerExit(GameObject other) { inside--; if (inside == 0 && gameObject.light != null) gameObject.light.color = Color.white; }
    public override void OnDestroy() { Debug.Log("zone removed"); }
}
