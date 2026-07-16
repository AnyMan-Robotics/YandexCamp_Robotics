using System;
using UnityEngine;

/// <summary>
/// Пересылает события физических столкновений своего GameObject'а наружу через C#-события.
/// Unity шлёт OnCollisionEnter/OnCollisionStay тому GameObject'у, на котором реально висит
/// задействованный Collider — не обязательно тому, где Rigidbody, если коллайдеры составной
/// модели раскиданы по дочерним объектам (как у импортированного робота). RobotBrain развешивает
/// этот компонент на все свои коллайдеры в Initialize(), чтобы ловить столкновения независимо
/// от точной иерархии модели.
/// </summary>
public class CollisionRelay : MonoBehaviour
{
    public event Action<Collision> Entered;
    public event Action<Collision> Stayed;
    public event Action<Collision> Exited;

    private void OnCollisionEnter(Collision collision) => Entered?.Invoke(collision);
    private void OnCollisionStay(Collision collision) => Stayed?.Invoke(collision);
    private void OnCollisionExit(Collision collision) => Exited?.Invoke(collision);
}
