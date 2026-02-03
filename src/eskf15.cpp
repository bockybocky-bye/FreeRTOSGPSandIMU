// eskf15.cpp
#include "eskf15.h"
#include <math.h>
#include <string.h>
#include "Quaternion.h" // ต้องมั่นใจว่ามีฟังก์ชัน quat_update, quat_normalize, quat_to_R, quat_correct

// ---------------- small helpers ----------------
static inline float sqr(float x){ return x*x; }
static inline float clamp_min(float x, float mn){ return (x < mn) ? mn : x; }


static inline void skew3(const float w[3], float S[3][3]){
  // [w]x
  S[0][0]=0;      S[0][1]=-w[2]; S[0][2]= w[1];
  S[1][0]= w[2];  S[1][1]=0;     S[1][2]=-w[0];
  S[2][0]=-w[1];  S[2][1]= w[0]; S[2][2]=0;
}

// Helper: Inverse 3x3 โดยใช้ double เพื่อความแม่นยำ (ป้องกัน det เป็น 0 หรือใกล้ 0 มากๆ ใน float)
static bool inv3x3(const float A[3][3], float invA[3][3]){
  double det =
    (double)A[0][0]*(A[1][1]*A[2][2]-A[1][2]*A[2][1]) -
    (double)A[0][1]*(A[1][0]*A[2][2]-A[1][2]*A[2][0]) +
    (double)A[0][2]*(A[1][0]*A[2][1]-A[1][1]*A[2][0]);

  if (!isfinite(det) || fabs(det) < 1e-12) return false;
  double invdet = 1.0/det;

  invA[0][0] = (float)( (A[1][1]*A[2][2]-A[1][2]*A[2][1])*invdet );
  invA[0][1] = (float)(-(A[0][1]*A[2][2]-A[0][2]*A[2][1])*invdet );
  invA[0][2] = (float)( (A[0][1]*A[1][2]-A[0][2]*A[1][1])*invdet );

  invA[1][0] = (float)(-(A[1][0]*A[2][2]-A[1][2]*A[2][0])*invdet );
  invA[1][1] = (float)( (A[0][0]*A[2][2]-A[0][2]*A[2][0])*invdet );
  invA[1][2] = (float)(-(A[0][0]*A[1][2]-A[0][2]*A[1][0])*invdet );

  invA[2][0] = (float)( (A[1][0]*A[2][1]-A[1][1]*A[2][0])*invdet );
  invA[2][1] = (float)(-(A[0][0]*A[2][1]-A[0][1]*A[2][0])*invdet );
  invA[2][2] = (float)( (A[0][0]*A[1][1]-A[0][1]*A[1][0])*invdet );

  return true;
}

void eskf15_set_process_noise(eskf15_t* s,
                              float sigma_acc,
                              float sigma_gyro,
                              float sigma_bg_rw,
                              float sigma_ba_rw)
{
  if (!s) return;

  // clamp กันค่า 0 หรือ NaN
  if (!isfinite(sigma_acc))   sigma_acc   = s->sigma_acc;
  if (!isfinite(sigma_gyro))  sigma_gyro  = s->sigma_gyro;
  if (!isfinite(sigma_bg_rw)) sigma_bg_rw = s->sigma_bg_rw;
  if (!isfinite(sigma_ba_rw)) sigma_ba_rw = s->sigma_ba_rw;

  s->sigma_acc   = clamp_min(fabsf(sigma_acc),   1e-6f);
  s->sigma_gyro  = clamp_min(fabsf(sigma_gyro),  1e-6f);
  s->sigma_bg_rw = clamp_min(fabsf(sigma_bg_rw), 1e-9f);
  s->sigma_ba_rw = clamp_min(fabsf(sigma_ba_rw), 1e-9f);
}

// ============================================================
// ======================  API  ===============================
// ============================================================

void eskf15_init(eskf15_t* s){
  if (!s) return;
  memset(s, 0, sizeof(*s));

  // nominal orientation: identity
  s->q[0]=1.0f; s->q[1]=0; s->q[2]=0; s->q[3]=0;

  // ENU gravity default: +U up => g = [0,0,-9.80665]
  s->g_n[0]=0.0f; s->g_n[1]=0.0f; s->g_n[2]=-9.80665f;

  // default tuning
  s->sigma_acc    = 0.15f;    // m/s^2 (Noise density)
  s->sigma_gyro   = 0.01f;    // rad/s (Noise density)
  s->sigma_bg_rw  = 0.002f;   // rad/s/sqrt(s)
  s->sigma_ba_rw  = 0.02f;    // m/s^2/sqrt(s)

  // P diag init
  for(int i=0;i<15;i++){
    for(int j=0;j<15;j++) s->P[i][j]=0.0f;
    s->P[i][i]=1e-3f;
  }

  // Initial Uncertainties
  // Pos, Vel
  s->P[0][0]=1.0f; s->P[1][1]=1.0f; s->P[2][2]=1.0f;
  s->P[3][3]=1.0f; s->P[4][4]=1.0f; s->P[5][5]=1.0f;

  // Attitude (rad^2)
  s->P[6][6]=0.05f; s->P[7][7]=0.05f; s->P[8][8]=0.05f;

  // Bias
  s->P[9][9]  = 0.01f; s->P[10][10] = 0.01f; s->P[11][11] = 0.01f;
  s->P[12][12] = 0.2f;  s->P[13][13] = 0.2f;  s->P[14][14] = 0.2f;
}

// ---------- set nominal helpers ----------
void eskf15_set_quat(eskf15_t* s, const float q_body_to_nav[4]){
  if (!s || !q_body_to_nav) return;
  s->q[0]=q_body_to_nav[0];
  s->q[1]=q_body_to_nav[1];
  s->q[2]=q_body_to_nav[2];
  s->q[3]=q_body_to_nav[3];
  quat_normalize(s->q);
}

void eskf15_set_pos_vel(eskf15_t* s, const float p_enu[3], const float v_enu[3]){
  if (!s || !p_enu || !v_enu) return;
  s->p[0]=p_enu[0]; s->p[1]=p_enu[1]; s->p[2]=p_enu[2];
  s->v[0]=v_enu[0]; s->v[1]=v_enu[1]; s->v[2]=v_enu[2];
}

// ============================================================
// ==================== PREDICT (IMU) =========================
// ============================================================
void eskf15_predict(eskf15_t* s, const float gyro[3], const float acc[3], float dt){
  if (!s || !gyro || !acc) return;
  // ป้องกัน dt น้อยเกินไปจนคำนวณ matrix ไม่ได้ หรือ มากเกินไป
  if (!(dt > 1e-6f) || !isfinite(dt)) return;
  if (dt > 0.05f) dt = 0.05f; 

  // ------------------------------------------------------------
  // 0) debias IMU: w = wm - bg,   f = am - ba / a = am - ba
  float w[3] = { gyro[0]-s->bg[0], gyro[1]-s->bg[1], gyro[2]-s->bg[2] };
  float f_b[3] = { acc[0]-s->ba[0], acc[1]-s->ba[1], acc[2]-s->ba[2] };

  // ------------------------------------------------------------
  // 1) nominal propagation (Kinematics)
  
  // Update Quaternion
  quat_update(s->q, w[0], w[1], w[2], dt);
  quat_normalize(s->q);

  float Rnb[3][3];
  quat_to_R(s->q, Rnb);

  // a_n = Rnb * f_b + g_n
  float a_n[3] = {0,0,0};
  for(int i=0;i<3;i++){
    a_n[i] = s->g_n[i];
    for(int j=0;j<3;j++) a_n[i] += Rnb[i][j]*f_b[j];
  }

  // Position & Velocity update
  for(int i=0;i<3;i++){
    s->p[i] += s->v[i]*dt + 0.5f*a_n[i]*dt*dt;
    s->v[i] += a_n[i]*dt;
  }

  // ------------------------------------------------------------
  // 2) error-state linearized model Fc -> F = I + Fc*dt
  //
  // State order: [dp(3), dv(3), dtheta(3), dbg(3), dba(3)]
  //
  float Fc[15][15]; memset(Fc, 0, sizeof(Fc));

  // dp_dot = dv
  Fc[0][3]=1; Fc[1][4]=1; Fc[2][5]=1;

  // dv_dot = -R [f]x dtheta - R dba
  float Sf[3][3]; skew3(f_b, Sf);

  float M[3][3] = {0}; // M = R * [f]x
  for(int i=0;i<3;i++)
    for(int j=0;j<3;j++)
      for(int k=0;k<3;k++)
        M[i][j] += Rnb[i][k]*Sf[k][j];

  for(int i=0;i<3;i++)
    for(int j=0;j<3;j++)
      Fc[3+i][6+j] = -M[i][j]; // dtheta part

  for(int i=0;i<3;i++)
    for(int j=0;j<3;j++)
      Fc[3+i][12+j] = -Rnb[i][j]; // dba part

  // dtheta_dot = -[w]x dtheta - dbg
  float Sw[3][3]; skew3(w, Sw);
  for(int i=0;i<3;i++)
    for(int j=0;j<3;j++)
      Fc[6+i][6+j] = -Sw[i][j];

  Fc[6][9]  = -1; Fc[7][10] = -1; Fc[8][11] = -1; // dbg part

  // F = I + Fc dt
  float F[15][15];
  for(int i=0;i<15;i++){
    for(int j=0;j<15;j++){
      F[i][j] = (i==j ? 1.0f : 0.0f) + Fc[i][j]*dt;
    }
  }

  // ------------------------------------------------------------
  // 3) Covariance prediction: Pn = F P F^T + Q
  //
  // Step 3.1: FP = F * P
  float FP[15][15]; memset(FP, 0, sizeof(FP));
  for(int i=0;i<15;i++)
    for(int j=0;j<15;j++)
      for(int k=0;k<15;k++)
        FP[i][j] += F[i][k]*s->P[k][j];

  // Step 3.2: Pn = FP * F^T
  float Pn[15][15]; memset(Pn, 0, sizeof(Pn));
  for(int i=0;i<15;i++)
    for(int j=0;j<15;j++)
      for(int k=0;k<15;k++)
        Pn[i][j] += FP[i][k]*F[j][k]; // F^T

  // ------------------------------------------------------------
  // 4) Add Process Noise (Q) directly to Pn
  // Improved Physics-based Noise Model (Continuous to Discrete)
  
  float sa2  = s->sigma_acc  * s->sigma_acc;
  float sg2  = s->sigma_gyro * s->sigma_gyro;
  float sbg2 = s->sigma_bg_rw * s->sigma_bg_rw;
  float sba2 = s->sigma_ba_rw * s->sigma_ba_rw;

  float dt2 = dt*dt;
  float dt3 = dt2*dt;
  
  // คำนวณ Elements ของ Q Matrix
  // Pos-Vel correlation is important for GPS outages
  float q_pos_pos = sa2 * dt3 / 3.0f; 
  float q_pos_vel = sa2 * dt2 / 2.0f; 
  float q_vel_vel = sa2 * dt;
  float q_att_att = sg2 * dt;
  float q_bg_bg   = sbg2 * dt;
  float q_ba_ba   = sba2 * dt;

  // Add Q to Pn
  for(int i=0; i<3; i++){
    // Position & Velocity block (correlated)
    Pn[i][i]     += q_pos_pos;
    Pn[3+i][3+i] += q_vel_vel;
    Pn[i][3+i]   += q_pos_vel; // Cross term
    Pn[3+i][i]   += q_pos_vel; // Symmetric

    // Attitude
    Pn[6+i][6+i] += q_att_att;

    // Biases (Random Walk)
    Pn[9+i][9+i]   += q_bg_bg;
    Pn[12+i][12+i] += q_ba_ba;
  }

  // enforce symmetry and copy back
  for(int i=0;i<15;i++){
    for(int j=i+1;j<15;j++){
      float sym = 0.5f*(Pn[i][j] + Pn[j][i]);
      Pn[i][j]=Pn[j][i]=sym;
    }
  }
  memcpy(s->P, Pn, sizeof(Pn));
}

// ============================================================
// ============== UPDATE (shared linear 3D) ===================
// ============================================================
// meas_is_pos=1 => z = p + n, H selects dp
// meas_is_pos=0 => z = v + n, H selects dv
static int eskf_update_linear3(eskf15_t* s,
                               const float z[3],
                               int meas_is_pos,
                               float sigma_xy,
                               float sigma_z)
{
  if (!s || !z) return 0;

  const int base = meas_is_pos ? 0 : 3; // dp start=0, dv start=3

  // residual r = z - h
  float r[3];
  if (meas_is_pos){
    r[0]=z[0]-s->p[0]; r[1]=z[1]-s->p[1]; r[2]=z[2]-s->p[2];
  } else {
    r[0]=z[0]-s->v[0]; r[1]=z[1]-s->v[1]; r[2]=z[2]-s->v[2];
  }

  // R (Measurement Noise)
  float Rm[3][3] = {
    { sigma_xy*sigma_xy, 0, 0 },
    { 0, sigma_xy*sigma_xy, 0 },
    { 0, 0, sigma_z*sigma_z }
  };

  // S = H P H^T + R
  // H is just a selector matrix, so H P H^T is submatrix of P
  float S[3][3];
  for(int i=0;i<3;i++)
    for(int j=0;j<3;j++)
      S[i][j] = s->P[base+i][base+j] + Rm[i][j];

  float invS[3][3];
  if (!inv3x3(S, invS)) return 0; // Abort if singular

  // K = P H^T * invS
  float K[15][3]; memset(K, 0, sizeof(K));
  for(int i=0;i<15;i++){
    for(int j=0;j<3;j++){
      // H^T selects columns base..base+2
      float sum=0.0f;
      for(int k=0;k<3;k++) sum += s->P[i][base+k]*invS[k][j];
      K[i][j]=sum;
    }
  }

  // dx = K * r
  float dx[15]; memset(dx, 0, sizeof(dx));
  for(int i=0;i<15;i++){
    dx[i] = K[i][0]*r[0] + K[i][1]*r[1] + K[i][2]*r[2];
  }

  // -------- inject into nominal --------
  s->p[0]+=dx[0]; s->p[1]+=dx[1]; s->p[2]+=dx[2];
  s->v[0]+=dx[3]; s->v[1]+=dx[4]; s->v[2]+=dx[5];

  float dtheta[3] = { dx[6], dx[7], dx[8] };
  quat_correct(s->q, dtheta);
  quat_normalize(s->q);

  s->bg[0]+=dx[9];  s->bg[1]+=dx[10]; s->bg[2]+=dx[11];
  s->ba[0]+=dx[12]; s->ba[1]+=dx[13]; s->ba[2]+=dx[14];

  // -------- Joseph form covariance update --------
  // P = (I - KH) P (I - KH)^T + K R K^T
  
  // 1. IMKH = I - K H
  float IMKH[15][15]; memset(IMKH, 0, sizeof(IMKH));
  for(int i=0;i<15;i++) IMKH[i][i]=1.0f;

  for(int i=0;i<15;i++){
    for(int j=0;j<3;j++){
      IMKH[i][base+j] -= K[i][j];
    }
  }

  // 2. Temp = IMKH * P
  float temp[15][15]; memset(temp, 0, sizeof(temp));
  for(int i=0;i<15;i++)
    for(int j=0;j<15;j++)
      for(int k=0;k<15;k++)
        temp[i][j] += IMKH[i][k]*s->P[k][j];

  // 3. Pn = Temp * IMKH^T
  float Pn[15][15]; memset(Pn, 0, sizeof(Pn));
  for(int i=0;i<15;i++)
    for(int j=0;j<15;j++)
      for(int k=0;k<15;k++)
        Pn[i][j] += temp[i][k]*IMKH[j][k]; // (I-KH)^T

  // 4. Add K R K^T
  float KR[15][3]; memset(KR, 0, sizeof(KR));
  for(int i=0;i<15;i++)
    for(int j=0;j<3;j++)
      for(int k=0;k<3;k++)
        KR[i][j] += K[i][k]*Rm[k][j];

  for(int i=0;i<15;i++)
    for(int j=0;j<15;j++)
      for(int k=0;k<3;k++)
        Pn[i][j] += KR[i][k]*K[j][k];

  // -------- ESKF reset Jacobian on attitude error --------
  // หลังจากเอา dtheta ไปหมุน q แล้ว Error ของ q จะกลายเป็น 0
  // แต่ P ยังเก็บความไม่แน่นอนเดิมอยู่ จึงต้อง Project P ด้วย G
  // G = I - 0.5 [dtheta]x  (approx for small angles)
  
  float G[15][15]; memset(G, 0, sizeof(G));
  for(int i=0;i<15;i++) G[i][i]=1.0f;

  float Sd[3][3]; skew3(dtheta, Sd);
  // G matrix only affects attitude block (6,7,8)
  for(int i=0;i<3;i++)
    for(int j=0;j<3;j++)
      G[6+i][6+j] = (i==j ? 1.0f : 0.0f) - 0.5f*Sd[i][j];

  // Apply G P G^T
  float GP[15][15]; memset(GP, 0, sizeof(GP));
  for(int i=0;i<15;i++)
    for(int j=0;j<15;j++)
      for(int k=0;k<15;k++)
        GP[i][j] += G[i][k]*Pn[k][j];

  float Prr[15][15]; memset(Prr, 0, sizeof(Prr));
  for(int i=0;i<15;i++)
    for(int j=0;j<15;j++)
      for(int k=0;k<15;k++)
        Prr[i][j] += GP[i][k]*G[j][k]; // G^T

  // Final Symmetry Check
  for(int i=0;i<15;i++){
    for(int j=i+1;j<15;j++){
      float sym = 0.5f*(Prr[i][j] + Prr[j][i]);
      Prr[i][j]=Prr[j][i]=sym;
    }
  }

  memcpy(s->P, Prr, sizeof(Prr));
  return 1;
}

// ============================================================
// =================== GPS UPDATE WRAPPERS ====================
// ============================================================

int eskf15_update_gps_pos(eskf15_t* s, const float gps_p_enu[3],
                          float sigma_xy, float sigma_z)
{
  return eskf_update_linear3(s, gps_p_enu, 1, sigma_xy, sigma_z);
}


// sigma_vxy ~ 0.2–0.5 m/s (ขึ้นกับ GPS คุณ)
//sigma_vz ใหญ่ ๆ เช่น 3–10 m/s ถ้ายังไม่มี vU จริง (เพื่อ “แทบไม่บังคับแกน U”)
int eskf15_update_gps_vel(eskf15_t* s, const float gps_v_enu[3],
                          float sigma_vxy, float sigma_vz)
{
  return eskf_update_linear3(s, gps_v_enu, 0, sigma_vxy, sigma_vz);
}

// ============================================================
// ============  OPTIMIZED SCALAR UPDATE (For Speed) ==========
// ============================================================
// ใช้สำหรับ update ค่าเดียว (เช่น Z หรือ Heading) เพื่อลดภาระ CPU
// เร็วกว่า eskf_update_linear3 มากเพราะไม่ต้องคูณ Matrix ใหญ่
static int eskf_update_scalar(eskf15_t* s, int state_idx, float measurement, float prediction, float sigma_meas) {
    if (!s) return 0;
    
    // 1. Calculate HPH' + R
    // H is [0...1...0] at state_idx
    // So HPH' is simply P[state_idx][state_idx]
    float Pxx = s->P[state_idx][state_idx];
    float R = sigma_meas * sigma_meas;
    float S = Pxx + R;
    
    if (fabsf(S) < 1e-9f) return 0; // Prevent div by zero
    float invS = 1.0f / S;
    
    // 2. Calculate Kalman Gain K = PH' * invS
    // PH' is simply the column P[:][state_idx]
    float K[15];
    for(int i=0; i<15; i++) {
        K[i] = s->P[i][state_idx] * invS;
    }
    
    // 3. Update Error State: dx = K * residual
    float residual = measurement - prediction;
    
    // Handle Heading Wrap-around (Only for Yaw state index 8)
    if (state_idx == 8) {
        while (residual > 3.14159265f) residual -= 6.2831853f;
        while (residual < -3.14159265f) residual += 6.2831853f;
    }
    
    float dx[15];
    for(int i=0; i<15; i++) dx[i] = K[i] * residual;
    
    // 4. Update Covariance P = (I - KH) P
    // Optimized: P[i][j] -= K[i] * P[state_idx][j]
    // Note: This is the simple form, usually sufficient for scalar updates.
    // If you need Joseph form stability for scalar, it costs more CPU.
    // For ESP32/Boat, this standard form is usually OK.
    
    for(int i=0; i<15; i++) {
        // Cache P[state_idx][j] to avoid repeated lookups if compiler doesn't optimize
        float P_idx_j_val = s->P[state_idx][i]; // P is symmetric P[state_idx][i] == P[i][state_idx]
        for(int j=0; j<15; j++) {
             // We use P[state_idx][j] because (H P) row is the state_idx row of P
             s->P[i][j] -= K[i] * s->P[state_idx][j]; 
        }
    }
    
    // Force Symmetry (Optional but good for stability)
    for(int i=0; i<15; i++) {
        for(int j=i+1; j<15; j++) {
            float avg = 0.5f * (s->P[i][j] + s->P[j][i]);
            s->P[i][j] = avg; 
            s->P[j][i] = avg;
        }
    }

    // 5. Injection (Correct Nominal State)
    s->p[0]+=dx[0]; s->p[1]+=dx[1]; s->p[2]+=dx[2];
    s->v[0]+=dx[3]; s->v[1]+=dx[4]; s->v[2]+=dx[5];

    float dtheta[3] = { dx[6], dx[7], dx[8] };
    quat_correct(s->q, dtheta);
    quat_normalize(s->q);

    s->bg[0]+=dx[9];  s->bg[1]+=dx[10]; s->bg[2]+=dx[11];
    s->ba[0]+=dx[12]; s->ba[1]+=dx[13]; s->ba[2]+=dx[14];
    
    // Note: We skip the G projection step here to save speed, 
    // assuming dtheta is small enough that G approx I.
    
    return 1;
}

// ============================================================
// ============  BOAT SPECIFIC FUNCTIONS  =====================
// ============================================================

// 1. Fake Z Constraint: บังคับให้เรืออยู่ที่ความสูง 0 (หรือระดับน้ำ)
// ใช้แก้ปัญหา GPS Altitude แกว่ง
void eskf15_update_height_constraint(eskf15_t* s, float target_z, float sigma_constraint) {
    // Measurement: Z position
    // State Index: 2 (Position Z)
    eskf_update_scalar(s, 2, target_z, s->p[2], sigma_constraint);
}

// 2. Heading Update: ใช้แก้ทิศไหลโดยใช้เข็มทิศ หรือ AHRS Yaw
// Meas_Yaw_Rad: มุมทิศจริงจาก Sensor (ต้องเป็นหน่วย Radians, -PI ถึง PI)
// Sigma_Yaw: ความน่าเชื่อถือของเข็มทิศ (ปกติ 0.1 - 0.2 rad)
void eskf15_update_heading(eskf15_t* s, float meas_yaw_rad, float sigma_yaw) {
    // เราต้องหามุม Yaw ปัจจุบันของ ESKF ก่อน
    float roll, pitch, curr_yaw;
    
    // *ต้องแน่ใจว่าในโปรเจคมีฟังก์ชัน quat_to_euler นะครับ*
    // ถ้าไม่มีให้เขียนเพิ่ม หรือแปลงเอาเองตรงนี้
    // สูตรแปลง Quat -> Yaw (Z-rotation) แบบคร่าวๆ
    float q0=s->q[0], q1=s->q[1], q2=s->q[2], q3=s->q[3];
    curr_yaw = atan2f(2.0f*(q0*q3 + q1*q2), 1.0f - 2.0f*(q2*q2 + q3*q3)); // atan2f(siny, cosy)

    // State Index: 8 (dTheta Z - Yaw Error)
    // สำหรับเรือที่โคลงไม่แรงมาก การแก้ Error Z (Index 8) ถือว่าใกล้เคียงกับการแก้ Global Yaw
    eskf_update_scalar(s, 8, meas_yaw_rad, curr_yaw, sigma_yaw);
}