using UnityEngine;

// 다리 끝(Tibia Tip)에 붙여주세요.
public class FootContact : MonoBehaviour
{
    public bool IsGrounded { get; private set; }

    // 바닥 오브젝트의 Tag를 반드시 "Ground"로 설정해야 합니다.
    void OnCollisionStay(Collision collision)
    {
        if (collision.gameObject.CompareTag("Ground")) IsGrounded = true;
    }

    void OnCollisionExit(Collision collision)
    {
        if (collision.gameObject.CompareTag("Ground")) IsGrounded = false;
    }
}