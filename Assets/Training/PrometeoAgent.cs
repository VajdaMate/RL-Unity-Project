using System.Collections;
using System.Collections.Generic;
using UnityEngine;
using Unity.MLAgents;
using Unity.MLAgents.Actuators;
using Unity.MLAgents.Sensors;

public class PrometeoAgent : Agent
{
    
    public PrometeoCarController carController;
    private Rigidbody carRigidbody;

    public Transform[] possibleParkingSpots;
    
    public Transform[] possibleSpawnPoints;

    public Transform targetIndicator;

    private Transform currentTargetSpot;
    private float lastDistanceToTarget;
    private float lastAngleToTarget;
    private float lastSteering;
    private Vector3 startingPosition = new Vector3(6f, 0.5351701f, 4f);
    private Quaternion startingRotation = Quaternion.Euler(0, 180, 0);

    public override void Initialize()
    {
        carRigidbody = GetComponent<Rigidbody>();
        if (carController == null)
        {
            carController = GetComponent<PrometeoCarController>();
        }
        
        // Ai legyen, ne heuristic
        if (carController != null)
        {
            carController.useAIControls = true;
        }
    }

    public override void OnEpisodeBegin()
    {
        // Sanity check, fizika reset
        if (carRigidbody != null)
        {
            carRigidbody.velocity = Vector3.zero;
            carRigidbody.angularVelocity = Vector3.zero;
        }

        // 5 random spawn pont közül egyet választ
        if (possibleSpawnPoints != null && possibleSpawnPoints.Length > 0)
        {
            Transform spawn = possibleSpawnPoints[Random.Range(0, possibleSpawnPoints.Length)];
            transform.position = spawn.position;
            transform.rotation = spawn.rotation;
        }
        else
        {
            // Biztosra
            transform.localPosition = startingPosition;
            transform.localRotation = startingRotation;
        }

        // Alapváltozók, angle és táv
        if (currentTargetSpot != null)
        {
            lastDistanceToTarget = Vector3.Distance(transform.position, currentTargetSpot.position);
            lastAngleToTarget = Vector3.Angle(transform.forward, currentTargetSpot.forward);
        }

        // Random spot, jelenleg 1, mert csak így működik
        if (possibleParkingSpots != null && possibleParkingSpots.Length > 0)
        {
            int randomIndex = Random.Range(0, possibleParkingSpots.Length);
            currentTargetSpot = possibleParkingSpots[randomIndex];

            // Kék cucc mozgatása
            if (targetIndicator != null)
            {
                targetIndicator.position = currentTargetSpot.position;
                targetIndicator.rotation = currentTargetSpot.rotation;
            }
        }
    }

    public override void CollectObservations(VectorSensor sensor)
    {
        // Relatív observations

        if (currentTargetSpot != null)
        {
            //Táv
            sensor.AddObservation(transform.InverseTransformPoint(currentTargetSpot.position));
            //angle
            sensor.AddObservation(transform.InverseTransformDirection(currentTargetSpot.forward));
        }
        else
        {
            sensor.AddObservation(Vector3.zero);
            sensor.AddObservation(Vector3.forward);
        }

        if (carRigidbody != null)
        {
            // Drift vagy előre
            sensor.AddObservation(transform.InverseTransformDirection(carRigidbody.velocity));
            
            // Angular velocity
            sensor.AddObservation(transform.InverseTransformDirection(carRigidbody.angularVelocity));
        }
        else
        {
            sensor.AddObservation(Vector3.zero);
            sensor.AddObservation(Vector3.zero);
        }

        // 12 a spaceben + ray3d
    }

    public override void OnActionReceived(ActionBuffers actions)
    {
        var continuousActions = actions.ContinuousActions;
        float actionThrottle = continuousActions[0]; 
        float actionSteering = continuousActions[1]; 
        float actionHandbrake = continuousActions[2]; 

        // Jitter ellenes penalty
        float steeringChange = Mathf.Abs(actionSteering - lastSteering);
        AddReward(-steeringChange * 0.001f);
        lastSteering = actionSteering;

        // Wrapper
        if (carController != null)
        {
            carController.aiThrottleInput = actionThrottle;
            carController.aiSteeringInput = actionSteering;
            carController.aiHandbrakeInput = actionHandbrake > 0f;
        }

        // Target spot táv alapján reward
        if (currentTargetSpot != null)
        {
            float distanceToTarget = Vector3.Distance(transform.position, currentTargetSpot.position);
            float angleToTarget = Vector3.Angle(transform.forward, currentTargetSpot.forward);

            // Base penalty, gyorsabb parkolásért
            if (MaxStep > 0)
            {
                AddReward(-1f / MaxStep);
            }

            // Checkpoint helyett minél közelebb annál több reward
            float lastPotential = 5.0f / (lastDistanceToTarget + 1.0f);
            float currentPotential = 5.0f / (distanceToTarget + 1.0f);
            
            float distanceReward = currentPotential - lastPotential;
            AddReward(distanceReward);

            // Haladás sebesség reward, lehet tolatni is
            float approachSpeed = lastDistanceToTarget - distanceToTarget;
            AddReward(approachSpeed * 1.0f);

            // Normális szögben álljon be ha közel van
            if (distanceToTarget < 5.0f)
            {
                // Tolat vagy előre
                float currentMinAngle = Mathf.Min(angleToTarget, 180f - angleToTarget);
                float lastMinAngle = Mathf.Min(lastAngleToTarget, 180f - lastAngleToTarget);
                
                float angleDelta = lastMinAngle - currentMinAngle;
                AddReward(angleDelta * 0.005f); 
                
                // Lassítson ha közel van, nem teljesen működik, de ehh
                if (carRigidbody.velocity.magnitude > 2.0f)
                {
                    AddReward(-0.005f);
                }
            }

            lastDistanceToTarget = distanceToTarget;
            lastAngleToTarget = angleToTarget;

            // Jó helyen és jó szögben álljon meg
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
        
        continuousActionsOut[0] = 0f; 
        continuousActionsOut[1] = 0f; 
        continuousActionsOut[2] = 0f; 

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
