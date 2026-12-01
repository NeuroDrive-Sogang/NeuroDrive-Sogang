using UnityEngine;

public class WaypointFollower : MonoBehaviour
{
    [Header("Path")]
    public Transform[] waypoints;
    public bool loop = true;

    [Header("Movement")]
    public float speed = 3.0f;          // m/s
    public float turnSpeed = 90.0f;     // deg/s
    public float waypointRadius = 0.3f;

    private Rigidbody rb;
    private int currentWaypoint = 0;

    private void Start()
    {
        rb = GetComponent<Rigidbody>();

        if (rb == null)
        {
            Debug.LogError("WaypointFollower: Rigidbody is required.");
            enabled = false;
            return;
        }

        if (waypoints == null || waypoints.Length == 0)
        {
            Debug.LogError("WaypointFollower: No waypoints assigned.");
            enabled = false;
            return;
        }
    }

    private void FixedUpdate()
    {
        Transform target = waypoints[currentWaypoint];

        Vector3 direction = target.position - rb.position;

        // 높이 차이는 조향 방향 계산에서 제외
        direction.y = 0f;

        float distance = direction.magnitude;

        // waypoint 도착
        if (distance <= waypointRadius)
        {
            GoToNextWaypoint();
            return;
        }

        if (direction.sqrMagnitude < 0.0001f)
            return;

        // 원하는 방향
        Quaternion targetRotation =
            Quaternion.LookRotation(direction.normalized, Vector3.up);

        // 부드럽게 회전
        Quaternion newRotation =
            Quaternion.RotateTowards(
                rb.rotation,
                targetRotation,
                turnSpeed * Time.fixedDeltaTime
            );

        rb.MoveRotation(newRotation);

        // 차량의 정면 방향으로 이동
        Vector3 movement =
            transform.forward * speed * Time.fixedDeltaTime;

        rb.MovePosition(rb.position + movement);
    }

    private void GoToNextWaypoint()
    {
        currentWaypoint++;

        if (currentWaypoint >= waypoints.Length)
        {
            if (loop)
            {
                currentWaypoint = 0;
            }
            else
            {
                currentWaypoint = waypoints.Length - 1;
                enabled = false;
            }
        }
    }
}