using UnityEngine;
using Unity.MLAgents;
using Unity.MLAgents.Actuators;
using Unity.MLAgents.Sensors;

public class TestAgent : Agent
{
    public override void CollectObservations(VectorSensor sensor)
    {
        // Отправляем Python три числа: X, Y и Z
        sensor.AddObservation(transform.localPosition);
    }

    public override void OnActionReceived(ActionBuffers actions)
    {
        // Получаем одно число от Python
        float action = actions.ContinuousActions[0];

        // Немного двигаем объект, просто чтобы действие использовалось
        transform.Translate(Vector3.right * action * Time.deltaTime);

        // Минимальная награда
        AddReward(0.001f);
    }

    public override void OnEpisodeBegin()
    {
        transform.localPosition = Vector3.zero;
    }
}