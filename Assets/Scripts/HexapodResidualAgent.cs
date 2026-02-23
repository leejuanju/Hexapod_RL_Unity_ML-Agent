using UnityEngine;
using Unity.MLAgents;
using Unity.MLAgents.Actuators;
using Unity.MLAgents.Sensors;

[RequireComponent(typeof(DecisionRequester))]
public class HexapodResidualAgent : Agent
{
    [Header("=== Target & Sensors ===")]
    public Transform target;
    public FootContact[] feetContacts; // 순서: L1, L2, L3, R1, R2, R3

    [Header("=== Map Settings ===")]
    // [요청] 범위를 5배 늘림 (4.0 -> 20.0). 
    // 주의: Ground 크기가 충분히 커야 로봇이 떨어지지 않습니다.
    public float spawnRadius = 50.0f;

    [Header("=== Joints Reference (Assign in Inspector) ===")]
    [Header("Left Legs")]
    public ArticulationBody L1_Coxa; public ArticulationBody L1_Femur; public ArticulationBody L1_Tibia;
    public ArticulationBody L2_Coxa; public ArticulationBody L2_Femur; public ArticulationBody L2_Tibia;
    public ArticulationBody L3_Coxa; public ArticulationBody L3_Femur; public ArticulationBody L3_Tibia;

    [Header("Right Legs")]
    public ArticulationBody R1_Coxa; public ArticulationBody R1_Femur; public ArticulationBody R1_Tibia;
    public ArticulationBody R2_Coxa; public ArticulationBody R2_Femur; public ArticulationBody R2_Tibia;
    public ArticulationBody R3_Coxa; public ArticulationBody R3_Femur; public ArticulationBody R3_Tibia;

    // 내부 관리용 배열
    private ArticulationBody[] L_Coxa_Arr, L_Femur_Arr, L_Tibia_Arr;
    private ArticulationBody[] R_Coxa_Arr, R_Femur_Arr, R_Tibia_Arr;
    private ArticulationBody[] allJoints;
    private ArticulationBody bodyRb;

    [Header("=== Base Gait Parameters (From Reference) ===")]
    public float gaitSpeed = 0.4f;      // 보행 속도 계수
    public float swingAmplitude = 18f;  // 다리 휘젓기 각도 (보폭)
    public float liftHeight = 20f;      // 다리 들기 높이
    public float stanceDepth = -5f;     // 기립 시 높이 (눌러주는 깊이)

    [Header("=== RL Settings ===")]
    public float residualLimit = 10.0f; // AI 보정 허용 각도 (+-10도)

    // 보행 상태 변수
    private float gaitTimer = 0f;
    // 회전 모멘트 계산용 (L: 1, R: -1) -> L1, L2, L3, R1, R2, R3 순서
    private float[] legYPos = { 1f, 1f, 1f, -1f, -1f, -1f };

    // 초기 위치 저장
    private Vector3 startPos;
    private Quaternion startRot;

    public override void Initialize()
    {
        // 1. 관절 배열 정리
        L_Coxa_Arr = new ArticulationBody[] { L1_Coxa, L2_Coxa, L3_Coxa };
        L_Femur_Arr = new ArticulationBody[] { L1_Femur, L2_Femur, L3_Femur };
        L_Tibia_Arr = new ArticulationBody[] { L1_Tibia, L2_Tibia, L3_Tibia };
        R_Coxa_Arr = new ArticulationBody[] { R1_Coxa, R2_Coxa, R3_Coxa };
        R_Femur_Arr = new ArticulationBody[] { R1_Femur, R2_Femur, R3_Femur };
        R_Tibia_Arr = new ArticulationBody[] { R1_Tibia, R2_Tibia, R3_Tibia };

        allJoints = new ArticulationBody[] {
            L1_Coxa, L1_Femur, L1_Tibia, L2_Coxa, L2_Femur, L2_Tibia, L3_Coxa, L3_Femur, L3_Tibia,
            R1_Coxa, R1_Femur, R1_Tibia, R2_Coxa, R2_Femur, R2_Tibia, R3_Coxa, R3_Femur, R3_Tibia
        };

        // 2. 물리 컴포넌트
        bodyRb = GetComponent<ArticulationBody>();
        if (bodyRb == null) bodyRb = GetComponentInChildren<ArticulationBody>();

        // 3. 시작 위치 저장 (16개 구역 대응)
        startPos = transform.position;
        startRot = transform.rotation;
    }

    public override void OnEpisodeBegin()
    {
        // 물리 초기화
        bodyRb.linearVelocity = Vector3.zero;
        bodyRb.angularVelocity = Vector3.zero;

        // 위치 리셋 (자기 구역 중심 근처)
        transform.position = startPos + new Vector3(Random.Range(-0.5f, 0.5f), 0, Random.Range(-0.5f, 0.5f));
        transform.rotation = startRot;

        // 관절 리셋
        foreach (var j in allJoints)
        {
            if (j != null)
            {
                j.jointPosition = new ArticulationReducedSpace(0f);
                j.linearVelocity = Vector3.zero;
                j.angularVelocity = Vector3.zero;
                SetTarget(j, 0);
            }
        }

        gaitTimer = 0f;
        MoveTarget();
    }

    // 타겟 이동 (자기 구역 중심 기준)
    void MoveTarget()
    {
        if (target == null) return;
        Vector3 potentialPos = Vector3.zero;

        for (int i = 0; i < 10; i++)
        {
            float randomX = Random.Range(-spawnRadius, spawnRadius);
            float randomZ = Random.Range(-spawnRadius, spawnRadius);
            potentialPos = startPos + new Vector3(randomX, 0.5f, randomZ);

            // 로봇과 충분히 떨어진 곳에 생성
            if (Vector3.Distance(potentialPos, transform.position) > 4.0f)
            {
                target.position = potentialPos;
                return;
            }
        }
        target.position = potentialPos;
    }

    public override void CollectObservations(VectorSensor sensor)
    {
        if (target == null) return;

        Vector3 dirToTarget = (target.position - transform.position).normalized;
        sensor.AddObservation(transform.InverseTransformDirection(dirToTarget));     // 3
        sensor.AddObservation(Vector3.Distance(transform.position, target.position));// 1
        sensor.AddObservation(transform.InverseTransformDirection(bodyRb.linearVelocity)); // 3
        sensor.AddObservation(transform.up); // 3
        sensor.AddObservation(gaitTimer % 1.0f); // 1 (Phase Info)

        // 접지 센서 (6)
        foreach (var foot in feetContacts)
        {
            if (foot != null) sensor.AddObservation(foot.IsGrounded ? 1f : 0f);
            else sensor.AddObservation(0f);
        }
    }

    // [핵심] Tripod 궤적 계산 함수 (참고 코드 이식)
    void GetTripodTrajectory(float phase, out float normX, out float normZ)
    {
        normX = 0;
        normZ = 0;

        if (phase < 0.5f) // Swing Phase (다리 들기)
        {
            float swPhase = phase * 2.0f;
            // Cycloid 곡선 적용
            float cycloidX = swPhase - (1f / (2f * Mathf.PI)) * Mathf.Sin(2f * Mathf.PI * swPhase);
            normX = (cycloidX - 0.5f) * 2.0f;
            normZ = 0.5f * (1f - Mathf.Cos(2f * Mathf.PI * swPhase));
        }
        else // Stance Phase (다리 내리고 밀기)
        {
            float stPhase = (phase - 0.5f) * 2.0f;
            // 선형 이동
            normX = (0.5f - stPhase) * 2.0f;
            normZ = 0f;
        }
    }

    public override void OnActionReceived(ActionBuffers actions)
    {
        var continuousActions = actions.ContinuousActions;

        // [A] AI 입력: 전진 속도 & 회전 속도
        float vx = Mathf.Clamp(continuousActions[0], -1f, 1f); // Forward
        float wz = Mathf.Clamp(continuousActions[1], -1f, 1f); // Turn

        // 이동 중일 때만 타이머 갱신
        if (Mathf.Abs(vx) > 0.01f || Mathf.Abs(wz) > 0.01f)
        {
            gaitTimer += Time.fixedDeltaTime * gaitSpeed;
        }

        float rawProgress = gaitTimer % 1.0f;

        // [B] 6개 다리 제어 루프
        for (int i = 0; i < 6; i++)
        {
            // 인덱스 매핑: 0,1,2(Left) / 3,4,5(Right)
            bool isLeft = (i < 3);
            int legLocalIndex = i % 3; // 0, 1, 2

            // Tripod 그룹핑: (L1, L3, R2) vs (L2, R1, R3)
            // L1(0), L3(2), R2(4) -> Group A
            bool isGroupA = (i == 0 || i == 2 || i == 4);
            float phase = isGroupA ? rawProgress : (rawProgress + 0.5f) % 1.0f;

            // 회전 모멘트 적용 속도
            float legVx = vx - (wz * legYPos[i]);

            // 궤적 계산
            float normX, normZ;
            GetTripodTrajectory(phase, out normX, out normZ);

            // 목표 각도 계산 (Base Gait)
            float targetCoxa = normX * swingAmplitude * legVx;
            float targetZ = (normZ * liftHeight);

            // Stance Phase일 때는 깊이 눌러줌
            if (phase >= 0.5f) targetZ = stanceDepth;

            // 좌우 대칭 부호
            float sideSign = isLeft ? -1f : 1f;

            // [C] AI Residual 적용 (인덱스 2부터 시작, 다리당 3개)
            int actIdx = 2 + (i * 3);
            float resCoxa = continuousActions[actIdx] * residualLimit;
            float resFemur = continuousActions[actIdx + 1] * residualLimit;
            float resTibia = continuousActions[actIdx + 2] * residualLimit;

            // 최종 적용 (Base + Residual)
            // 참고 코드 로직: Coxa는 -target * sideSign
            ApplyJoint(i, isLeft, legLocalIndex,
                (-targetCoxa * sideSign) + resCoxa,
                (targetZ * sideSign) + resFemur,
                ((targetZ * 0.8f) * sideSign) + resTibia
            );

            // [D] 접지 보상 (3점 지지 안정성)
            // Stance Phase(0.5 ~ 1.0)인 다리는 반드시 땅에 닿아 있어야 함
            CheckGround(i, phase >= 0.5f);
        }

        // [E] 전체 보상 계산
        CalculateRewards(vx, wz);
    }

    void ApplyJoint(int globalIndex, bool isLeft, int localIdx, float tCoxa, float tFemur, float tTibia)
    {
        ArticulationBody coxa = isLeft ? L_Coxa_Arr[localIdx] : R_Coxa_Arr[localIdx];
        ArticulationBody femur = isLeft ? L_Femur_Arr[localIdx] : R_Femur_Arr[localIdx];
        ArticulationBody tibia = isLeft ? L_Tibia_Arr[localIdx] : R_Tibia_Arr[localIdx];

        SetTarget(coxa, tCoxa);
        SetTarget(femur, tFemur);
        SetTarget(tibia, tTibia);
    }

    void CalculateRewards(float moveInput, float turnInput)
    {
        // 1. 목표 방향 속도 보상
        Vector3 dirToTarget = (target.position - transform.position).normalized;
        float vDot = Vector3.Dot(bodyRb.linearVelocity, dirToTarget);
        AddReward(vDot * 0.05f); // 전진하면 점수

        // 2. 타겟 도달
        // [중요] 타겟 범위가 3.0f 이내면 성공 처리 (덩치 고려)
        if (Vector3.Distance(transform.position, target.position) < 3.0f)
        {
            AddReward(20.0f); // 성공 보상 강화
            MoveTarget();
        }

        // 3. 넘어짐 페널티
        if (Vector3.Dot(transform.up, Vector3.up) < 0.5f)
        {
            SetReward(-1.0f);
            EndEpisode();
        }
    }

    void CheckGround(int globalIndex, bool shouldBeGrounded)
    {
        if (feetContacts[globalIndex] == null) return;

        bool isGrounded = feetContacts[globalIndex].IsGrounded;

        if (shouldBeGrounded) // Stance Phase (땅을 밀어야 함)
        {
            if (isGrounded) AddReward(0.005f); // 잘 밟고 있음 (보상 강화)
            else AddReward(-0.01f);            // 떠 있음 (페널티 강화)
        }
        else // Swing Phase (다리를 들어야 함)
        {
            if (isGrounded) AddReward(-0.005f); // 끌림 (페널티)
        }
    }

    void SetTarget(ArticulationBody j, float v)
    {
        if (j != null)
        {
            var d = j.xDrive;
            d.target = v;
            j.xDrive = d;
        }
    }

    public override void Heuristic(in ActionBuffers actionsOut)
    {
        var acts = actionsOut.ContinuousActions;
        acts[0] = Input.GetAxis("Vertical");   // W/S
        acts[1] = Input.GetAxis("Horizontal"); // A/D
        for (int i = 2; i < 20; i++) acts[i] = 0f;
    }
}