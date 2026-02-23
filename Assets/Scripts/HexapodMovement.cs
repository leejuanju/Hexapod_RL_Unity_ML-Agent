using UnityEngine;
using UnityEngine.InputSystem;

public class HexapodMovement : MonoBehaviour
{
    [Header("Joints Reference")]
    public ArticulationBody[] L_Coxa = new ArticulationBody[3];
    public ArticulationBody[] L_Femur = new ArticulationBody[3];
    public ArticulationBody[] L_Tibia = new ArticulationBody[3];

    public ArticulationBody[] R_Coxa = new ArticulationBody[3];
    public ArticulationBody[] R_Femur = new ArticulationBody[3];
    public ArticulationBody[] R_Tibia = new ArticulationBody[3];

    [Header("Walking Parameters")]
    public float speed = 2.0f;       // 보행 속도
    public float maxStride = 20.0f;  // 최대 보폭 각도
    public float turnRate = 20.0f;   // 회전 시 보폭 각도 (회전 감도)
    public float liftZ = 15.0f;      // 다리 들기 높이

    [Header("Debug Info")]
    [SerializeField] private Vector2 inputDir;
    [SerializeField] private float currentPhase;

    void Update()
    {
        // 1. WASD 입력 감지 (New Input System)
        inputDir = Vector2.zero;
        if (Keyboard.current != null)
        {
            if (Keyboard.current.wKey.isPressed) inputDir.y += 1;
            if (Keyboard.current.sKey.isPressed) inputDir.y -= 1;
            if (Keyboard.current.dKey.isPressed) inputDir.x += 1; // 우회전
            if (Keyboard.current.aKey.isPressed) inputDir.x -= 1; // 좌회전
        }

        // 입력이 있는지 확인 (약간의 오차 허용)
        if (inputDir.sqrMagnitude > 0.01f)
        {
            // 시간 기반 페이즈 계산
            currentPhase = (Time.time * speed) % 1.0f;

            // 입력에 따라 왼쪽/오른쪽 다리의 보폭을 다르게 계산
            CalculateStepAndMove(currentPhase);
        }
        else
        {
            // 입력이 없으면 기본 자세로 복귀
            ResetToCenter();
            // 걷기 멈춤 시 페이즈 초기화가 필요하다면 아래 주석 해제
            // currentPhase = 0; 
        }
    }

    void CalculateStepAndMove(float globalPhase)
    {
        // 탱크 방식(Differential Drive) 로직 적용
        // 입력 Y(전진/후진) + 입력 X(회전)

        // 왼쪽 다리 목표 보폭: 전진(Y) + 우회전(X) (오른쪽으로 돌려면 왼쪽이 더 많이 움직여야 함)
        float leftStrideTarget = (inputDir.y * maxStride) + (inputDir.x * turnRate);

        // 오른쪽 다리 목표 보폭: 전진(Y) - 우회전(X) (오른쪽으로 돌려면 오른쪽은 덜 움직이거나 뒤로 가야 함)
        float rightStrideTarget = (inputDir.y * maxStride) - (inputDir.x * turnRate);

        // 보폭 제한 (하드웨어 손상 방지)
        leftStrideTarget = Mathf.Clamp(leftStrideTarget, -maxStride, maxStride);
        rightStrideTarget = Mathf.Clamp(rightStrideTarget, -maxStride, maxStride);

        // 트라이포드 게이트 페이즈 설정
        float phaseA = globalPhase;
        float phaseB = (globalPhase + 0.5f) % 1.0f;

        // Group A: L1, R2, L3
        ApplyLegMovement(0, phaseA, true, leftStrideTarget);   // L1
        ApplyLegMovement(1, phaseA, false, rightStrideTarget); // R2
        ApplyLegMovement(2, phaseA, true, leftStrideTarget);   // L3

        // Group B: R1, L2, R3
        ApplyLegMovement(0, phaseB, false, rightStrideTarget); // R1
        ApplyLegMovement(1, phaseB, true, leftStrideTarget);   // L2
        ApplyLegMovement(2, phaseB, false, rightStrideTarget); // R3
    }

    // 기존 함수 수정: strideX를 전역변수가 아닌 매개변수(currentStride)로 받음
    void ApplyLegMovement(int index, float phase, bool isLeft, float currentStride)
    {
        float xOffset = 0;
        float zOffset = 0;

        // 0.0 ~ 0.5: Swing Phase (다리를 들고 목표 지점으로 이동)
        if (phase < 0.5f)
        {
            float t = phase * 2.0f;
            // -stride에서 +stride로 이동 (공중에서 앞으로 내딛기)
            // 주의: 후진 시 currentStride가 음수가 되어 반대로 작동함
            xOffset = Mathf.Lerp(-currentStride, currentStride, t);
            zOffset = Mathf.Sin(t * Mathf.PI) * liftZ;
        }
        // 0.5 ~ 1.0: Stance Phase (다리를 내리고 지면을 밈)
        else
        {
            float t = (phase - 0.5f) * 2.0f;
            // +stride에서 -stride로 이동 (지면을 딛고 몸을 밈)
            xOffset = Mathf.Lerp(currentStride, -currentStride, t);
            zOffset = 0;
        }

        // 왼쪽/오른쪽 관절 회전 방향 보정
        // (로봇 모델에 따라 오른쪽 Coxa의 +회전이 다리를 뒤로 보내는지 앞으로 보내는지 확인 필요)
        // 일반적인 경우: 왼쪽과 오른쪽의 축이 대칭이므로 부호를 반대로 줌

        if (isLeft)
        {
            SetTarget(L_Coxa[index], xOffset);
            SetTarget(L_Femur[index], zOffset);
            SetTarget(L_Tibia[index], zOffset * 0.6f);
        }
        else
        {
            // 오른쪽 다리는 X축 회전 방향이 반대인 경우가 많으므로 -1을 곱함
            // 만약 오른쪽 다리가 반대로 움직인다면 이 -1 부호를 제거하거나 조정하세요.
            SetTarget(R_Coxa[index], xOffset * -1.0f);
            SetTarget(R_Femur[index], zOffset);
            SetTarget(R_Tibia[index], zOffset * 0.6f);
        }
    }

    void SetTarget(ArticulationBody joint, float target)
    {
        if (joint == null) return;
        var drive = joint.xDrive;
        drive.target = target;
        joint.xDrive = drive;
    }

    void ResetToCenter()
    {
        for (int i = 0; i < 3; i++)
        {
            SetTarget(L_Coxa[i], 0); SetTarget(L_Femur[i], 0); SetTarget(L_Tibia[i], 0);
            SetTarget(R_Coxa[i], 0); SetTarget(R_Femur[i], 0); SetTarget(R_Tibia[i], 0);
        }
    }
}