using System;
using System.Collections.Generic;

namespace Nexus
{
    /// <summary>
    /// Base class of every game script. Public instance fields of supported types (bool, int, float, string, Vector3, Color, GameObject, enums) appear in the Inspector
    /// and are saved with the scene. Several scripts can be attached to one object. Exceptions thrown from any callback are caught, reported to the NEXUS console with
    /// class / object / stack, and the script is disabled after repeated failures; they never reach the engine.
    /// Lifecycle: OnCreate (all new scripts, before any OnStart) -> OnStart (first frame the script is enabled and the object active) -> OnUpdate / OnFixedUpdate -> OnDestroy.
    /// </summary>
    public abstract class NexusBehaviour
    {
        public GameObject gameObject { get; internal set; }
        public Transform transform => gameObject.transform;

        public virtual void OnCreate() { }
        public virtual void OnStart() { }
        public virtual void OnUpdate() { }
        public virtual void OnFixedUpdate() { }
        public virtual void OnDestroy() { }
        public virtual void OnEnable() { }
        public virtual void OnDisable() { }

        public virtual void OnCollisionEnter(Collision collision) { }
        public virtual void OnCollisionStay(Collision collision) { }
        public virtual void OnCollisionExit(Collision collision) { }
        public virtual void OnTriggerEnter(GameObject other) { }
        public virtual void OnTriggerStay(GameObject other) { }
        public virtual void OnTriggerExit(GameObject other) { }

        public T GetScript<T>() where T : NexusBehaviour => gameObject.GetScript<T>();
        public static GameObject Instantiate(GameObject source, GameObject parent = null) => GameObject.Instantiate(source, parent);
        public static bool Destroy(GameObject go) => GameObject.Destroy(go);
    }
}
