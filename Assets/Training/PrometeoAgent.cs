using System.Collections;
using System.Collections.Generic;
using UnityEngine;
using Unity.MLAgents;
using Unity.MLAgents.Actuators;
using Unity.MLAgents.Sensors;

public class PrometeoAgent : Agent
{
    [Header("References")]
    public PrometeoCarController carController;
    private Rigidbody carRigidbody;

    [Header("Parking Setup")]
    [Tooltip("List of all valid parking spots in the scene. Provide empty GameObjects rotated to face the correct parking direction.")]
    public Transform[] possibleParkingSpots;
    
    [Tooltip("List of all valid starting positions for the car. If empty, the car will spawn at its default location.")]
    public Transform[] possibleSpawnPoints;

    [Tooltip("The visual marker object to highlight the current random target spot.")]
    public Transform targetIndicator;

    private Transform currentTargetSpot;
    private float lastDistanceToTarget;
    private float lastAngleToTarget;
    private float lastSteering;

    [Header("Environment")]
    private Vector3 startingPosition = new Vector3(6f, 0.5351701f, 4f);
    private Quaternion startingRotation = Quaternion.Euler(0, 180, 0);

    public override void Initialize()
    {
        carRigidbody = GetComponent<Rigidbody>();
        if (carController == null)
        {
            carController = GetComponent<PrometeoCarController>();
        }
        
        // Ensure the Prometeo controller is set to AI controls
        if (carController != null)
        {
            carController.useAIControls = true;
        }
    }

    public override void OnEpisodeBegin()
    {
        // Reset car physics
        if (carRigidbody != null)
        {
            carRigidbody.velocity = Vector3.zero;
            carRigidbody.angularVelocity = Vector3.zero;
        }

        // Pick a random spawn point from the array
        if (possibleSpawnPoints != null && possibleSpawnPoints.Length > 0)
        {
            Transform spawn = possibleSpawnPoints[Random.Range(0, possibleSpawnPoints.Length)];
            transform.position = spawn.position;
            transform.rotation = spawn.rotation;
        }
        else
        {
            // Reset to default
            transform.localPosition = startingPosition;
            transform.localRotation = startingRotation;
        }

        // Initialize tracking variables for reward shaping
        if (currentTargetSpot != null)
        {
            lastDistanceToTarget = Vector3.Distance(transform.position, currentTargetSpot.position);
            lastAngleToTarget = Vector3.Angle(transform.forward, currentTargetSpot.forward);
        }

        // Pick a random parking spot
        if (possibleParkingSpots != null && possibleParkingSpots.Length > 0)
        {
            int randomIndex = Random.Range(0, possibleParkingSpots.Length);
            currentTargetSpot = possibleParkingSpots[randomIndex];

            // Move the visual indicator to the target spot
            if (targetIndicator != null)
            {
                targetIndicator.position = currentTargetSpot.position;
                targetIndicator.rotation = currentTargetSpot.rotation;
            }
        }
    }

    public override void CollectObservations(VectorSensor sensor)
    {
        // RELATIVE OBSERVATIONS (Massively improves learning speed)

        if (currentTargetSpot != null)
        {
            // 1. Where is the target relative to the car? (3 observations)
            // Example: (5, 0, 10) means 5m to the right, and 10m ahead.
            sensor.AddObservation(transform.InverseTransformPoint(currentTargetSpot.position));
            
            // 2. Which way is the parking lines pointing relative to the car? (3 observations)
            sensor.AddObservation(transform.InverseTransformDirection(currentTargetSpot.forward));
        }
        else
        {
            sensor.AddObservation(Vector3.zero);
            sensor.AddObservation(Vector3.forward);
        }

        if (carRigidbody != null)
        {
            // 3. Car's local velocity (3 observations)
            // This tells the car if it is driving straight (Z) or drifting sideways (X)
            sensor.AddObservation(transform.InverseTransformDirection(carRigidbody.velocity));
            
            // 4. Car's local spin/angular velocity (3 observations)
            sensor.AddObservation(transform.InverseTransformDirection(carRigidbody.angularVelocity));
        }
        else
        {
            sensor.AddObservation(Vector3.zero);
            sensor.AddObservation(Vector3.zero);
        }

        // Total: 12 observations (You MUST change Space Size to 12 in Behavior Parameters!)
    }

    public override void OnActionReceived(ActionBuffers actions)
    {
        var continuousActions = actions.ContinuousActions;
        float actionThrottle = continuousActions[0]; // -1 to 1
        float actionSteering = continuousActions[1]; // -1 to 1
        float actionHandbrake = continuousActions[2]; // -1 to 1, we map to bool

        // --- STEERING SMOOTHNESS PENALTY ---
        float steeringChange = Mathf.Abs(actionSteering - lastSteering);
        AddReward(-steeringChange * 0.001f);
        lastSteering = actionSteering;

        // Pass actions to the car controller
        if (carController != null)
        {
            carController.aiThrottleInput = actionThrottle;
            carController.aiSteeringInput = actionSteering;
            carController.aiHandbrakeInput = actionHandbrake > 0f;
        }

        // Reward calculation based on target spot
        if (currentTargetSpot != null)
        {
            float distanceToTarget = Vector3.Distance(transform.position, currentTargetSpot.position);
            float angleToTarget = Vector3.Angle(transform.forward, currentTargetSpot.forward);

            // Small continuous penalty to encourage faster parking
            if (MaxStep > 0)
            {
                AddReward(-1f / MaxStep);
            }

            // --- POTENTIAL-BASED REWARD SHAPING (EXPONENTIAL GRAVITY WELL) ---
            // The reward multiplier gets exponentially larger the closer the car gets.
            // Potential formula: 5.0 / (distance + 1.0)
            float lastPotential = 5.0f / (lastDistanceToTarget + 1.0f);
            float currentPotential = 5.0f / (distanceToTarget + 1.0f);
            
            float distanceReward = currentPotential - lastPotential;
            AddReward(distanceReward);

            // --- APPROACH SPEED REWARD ---
            // Reward the rate of distance reduction. This encourages driving towards the target 
            // whether forwards or in reverse.
            float approachSpeed = lastDistanceToTarget - distanceToTarget;
            AddReward(approachSpeed * 1.0f);

            // --- ANGLE REWARD SHAPING ---
            // Only reward for aligning the angle if the car is relatively close to the spot
            if (distanceToTarget < 5.0f)
            {
                // Find the closest alignment (0 degrees or 180 degrees) for bidirectional parking
                float currentMinAngle = Mathf.Min(angleToTarget, 180f - angleToTarget);
                float lastMinAngle = Mathf.Min(lastAngleToTarget, 180f - lastAngleToTarget);
                
                float angleDelta = lastMinAngle - currentMinAngle;
                AddReward(angleDelta * 0.005f); 
                
                // --- SLOW AND STEADY ZONE ---
                // Penalize going too fast when close to the target to encourage a controlled stop
                if (carRigidbody.velocity.magnitude > 2.0f)
                {
                    AddReward(-0.005f);
                }
            }

            // Save the current values for the next step calculation
            lastDistanceToTarget = distanceToTarget;
            lastAngleToTarget = angleToTarget;

            // Success Condition: The car is fully inside the parking spot, facing correctly, and stopped
            bool isFacingRightWay = angleToTarget < 15f || angleToTarget > 165f;
            if (distanceToTarget < 1.5f && isFacingRightWay && carRigidbody.velocity.magnitude < 5f)
            {
                Debug.Log("Successfully Parked! Distance: " + distanceToTarget);
                AddReward(10f);
                EndEpisode();
            }
        }
    }

    public override void Heuristic(in ActionBuffers actionsOut)
    {
        var continuousActionsOut = actionsOut.ContinuousActions;
        
        continuousActionsOut[0] = 0f; // Throttle
        continuousActionsOut[1] = 0f; // Steering
        continuousActionsOut[2] = 0f; // Handbrake

        if (Input.GetKey(KeyCode.W))
            continuousActionsOut[0] = 1f;
        else if (Input.GetKey(KeyCode.S))
            continuousActionsOut[0] = -1f;

        if (Input.GetKey(KeyCode.D))
            continuousActionsOut[1] = 1f;
        else if (Input.GetKey(KeyCode.A))
            continuousActionsOut[1] = -1f;

        if (Input.GetKey(KeyCode.Space))
            continuousActionsOut[2] = 1f;
    }

    private void OnCollisionEnter(Collision collision)
    {
        if (collision.collider.CompareTag("Wall") || collision.collider.CompareTag("Parked Cars"))
        {
            AddReward(-5f);
            EndEpisode();
        }
    }
}
