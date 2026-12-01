using System.Collections;
using UnityEngine;

// Class name must match the file name (TrafficSignalTrigger.cs) or Unity cannot load the component.
[RequireComponent(typeof(Collider))]
public class TrafficSignalTrigger : MonoBehaviour
{
    [Header("Lights (whole objects are toggled, including everything inside them)")]
    [SerializeField] private GameObject greenLight;
    [SerializeField] private GameObject redLight;

    [Header("Target")]
    [SerializeField] private string targetTag = "Player";

    [Header("Timing")]
    [SerializeField] private float redDuration = 5.0f;
    [Tooltip("Seconds after the signal returns to green before the trigger can fire again.")]
    [SerializeField] private float rearmDelay = 30.0f;

    private bool isTriggered = false;

    private void Awake()
    {
        // TLController.Update() overwrites Light.enabled and the lamp materials every frame,
        // which would fight with this script. This trigger owns the signal, so turn it off.
        TLController controller = GetComponentInParent<TLController>();
        if (controller != null) controller.enabled = false;

        // The Traffic Light prefab ships with its Light components disabled.
        // Enable them once so that activating the object is enough to show the light.
        EnableLights(greenLight);
        EnableLights(redLight);
    }

    private void Reset()
    {
        // When the component is first added, make its collider a trigger.
        Collider col = GetComponent<Collider>();
        if (col != null) col.isTrigger = true;
    }

    private void Start()
    {
        Collider col = GetComponent<Collider>();
        if (col != null && !col.isTrigger)
            Debug.LogWarning($"[TrafficSignalTrigger] '{name}': Collider 'Is Trigger' is off, OnTriggerEnter will not fire.", this);

        // Default state: Green ON, Red OFF
        SetSignal(green: true, red: false);
    }

    private void OnTriggerEnter(Collider other)
    {
        if (isTriggered) return;
        if (!IsTarget(other)) return;

        StartCoroutine(TrafficSignalSequence());
    }

    // The vehicle's colliders live on Untagged child objects (Chassis, Wheels, ...);
    // only the root that owns the Rigidbody is tagged "Player". Check that root, not the child collider.
    private bool IsTarget(Collider other)
    {
        if (string.IsNullOrEmpty(targetTag)) return true;

        if (other.CompareTag(targetTag)) return true;

        Rigidbody rb = other.attachedRigidbody;
        if (rb != null && rb.CompareTag(targetTag)) return true;

        return other.transform.root.CompareTag(targetTag);
    }

    private IEnumerator TrafficSignalSequence()
    {
        isTriggered = true;

        // Switch to Red
        SetSignal(green: false, red: true);

        yield return new WaitForSeconds(redDuration);

        // Revert to Green
        SetSignal(green: true, red: false);

        // Disable trigger for the cooldown period
        Collider col = GetComponent<Collider>();
        if (col != null) col.enabled = false;

        yield return new WaitForSeconds(rearmDelay);

        // Re-arm the trigger
        if (col != null) col.enabled = true;
        isTriggered = false;
    }

    private void SetSignal(bool green, bool red)
    {
        if (greenLight != null) greenLight.SetActive(green);
        if (redLight != null) redLight.SetActive(red);
    }

    private static void EnableLights(GameObject obj)
    {
        if (obj == null) return;
        foreach (Light l in obj.GetComponentsInChildren<Light>(true)) l.enabled = true;
    }
}
