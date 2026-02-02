
#include <math.h>
#include "Quaternion.h"

// Quaternion propagation step
static inline void quat_mul(const float q1[4], const float q2[4], float q_out[4]) {
    float w1=q1[0], x1=q1[1], y1=q1[2], z1=q1[3];
    float w2=q2[0], x2=q2[1], y2=q2[2], z2=q2[3];

    q_out[0] = w1*w2 - x1*x2 - y1*y2 - z1*z2;
    q_out[1] = w1*x2 + x1*w2 + y1*z2 - z1*y2;
    q_out[2] = w1*y2 - x1*z2 + y1*w2 + z1*x2;
    q_out[3] = w1*z2 + x1*y2 - y1*x2 + z1*w2;
}

void quat_normalize(float q[4]) {
    float n = sqrtf(q[0]*q[0]+q[1]*q[1]+q[2]*q[2]+q[3]*q[3]);
    float inv = 1.0f / n;
    for(int i=0;i<4;i++) q[i]*=inv;
}

void quat_omega_matrix(const float w[3], float Om[4][4]) {
    float wx=w[0], wy=w[1], wz=w[2];
    Om[0][0]=0;   Om[0][1]=-wx; Om[0][2]=-wy; Om[0][3]=-wz;
    Om[1][0]=wx;  Om[1][1]=0;   Om[1][2]= wz; Om[1][3]=-wy;
    Om[2][0]=wy;  Om[2][1]=-wz; Om[2][2]=0;   Om[2][3]= wx;
    Om[3][0]=wz;  Om[3][1]= wy; Om[3][2]=-wx; Om[3][3]=0;
}

void quat_to_R(const float q[4], float R[3][3]) {
    float w=q[0], x=q[1], y=q[2], z=q[3];
    float ww=w*w, xx=x*x, yy=y*y, zz=z*z;
    float wx=w*x, wy=w*y, wz=w*z;
    float xy=x*y, xz=x*z, yz=y*z;

    R[0][0]= 1-2*(yy + zz); R[0][1]= 2*(xy - wz);  R[0][2]= 2*(xz + wy);
    R[1][0]= 2*(xy + wz); R[1][1]= 1-2*(xx + zz); R[1][2]= 2*(yz - wx);
    R[2][0]= 2*(xz - wy); R[2][1]= 2*(yz + wx); R[2][2]= 1-2*(xx + yy);
}

void euler_to_quat(float roll, float pitch, float yaw, float q[4])
{
    float cy = cosf(yaw * 0.5f);
    float sy = sinf(yaw * 0.5f);
    float cp = cosf(pitch * 0.5f);
    float sp = sinf(pitch * 0.5f);
    float cr = cosf(roll * 0.5f);
    float sr = sinf(roll * 0.5f);

    q[0] = cr*cp*cy + sr*sp*sy;  // w
    q[1] = sr*cp*cy - cr*sp*sy;  // x
    q[2] = cr*sp*cy + sr*cp*sy;  // y
    q[3] = cr*cp*sy - sr*sp*cy;  // z

    // normalize เผื่อเลขลอยตัวไม่เป๊ะ
    float n = sqrtf(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3]);
    float inv = 1.0f / n;
    for (int i=0;i<4;i++) q[i] *= inv;
}


void quat_update(float q[4], float wx, float wy, float wz, float dt)
{
    // ===== ZOH closed-form propagation =====
    // theta = ||w|| * dt
    float wnorm = sqrtf(wx*wx + wy*wy + wz*wz);

    float dq[4];

     if (wnorm < 1e-8f) {
        // small-angle fallback to avoid division by zero:
        // dq ≈ [1, 0.5*wx*dt, 0.5*wy*dt, 0.5*wz*dt]
        dq[0] = 1.0f;
        dq[1] = 0.5f * wx * dt;
        dq[2] = 0.5f * wy * dt;
        dq[3] = 0.5f * wz * dt;
    } else {
        float half_theta = 0.5f * wnorm * dt;
        float s = sinf(half_theta);
        float c = cosf(half_theta);

        // unit axis u = w / ||w||
        float ux = wx / wnorm;
        float uy = wy / wnorm;
        float uz = wz / wnorm;

        // dq = [cos(theta/2), u*sin(theta/2)]
        dq[0] = c;
        dq[1] = ux * s;
        dq[2] = uy * s;
        dq[3] = uz * s;
    }
    // q <- q ⊗ dq  (Right multiply: consistent with qdot = 0.5*q⊗w)
    float q_new[4];
    quat_mul(q, dq, q_new);

    q[0]=q_new[0]; q[1]=q_new[1]; q[2]=q_new[2]; q[3]=q_new[3];

    // normalize เพื่อไม่ให้ drift
    quat_normalize(q);
}

void predict_gravity(const float q[4], float a_pred[3]) {
    float Rnb[3][3];
    quat_to_R(q, Rnb);

    float g_n[3] = {0.0f, 0.0f, -9.80665f};

    for (int i = 0; i < 3; i++) {
        a_pred[i] = 0;
        for (int j = 0; j < 3; j++)
            a_pred[i] += Rnb[j][i] * g_n[j];  // world → body
    }
}

void quat_correct(float q[4], const float dtheta[3]) {
    // 1. สร้าง Quaternion ของ Error (Small angle approximation)
    // δq ≈ [1, 0.5*δθx, 0.5*δθy, 0.5*δθz]
    float dq[4];
    dq[0] = 1.0f;
    dq[1] = 0.5f * dtheta[0];
    dq[2] = 0.5f * dtheta[1];
    dq[3] = 0.5f * dtheta[2];


    // 3. คำนวณ q_new = q_old ⊗ dq (Right Multiply / Local Update)
    // สังเกต: qo (เก่า) จะคูณนำหน้า dq (Error)
    // q_new = q ⊗ dq
    float q_old[4] = {q[0], q[1], q[2], q[3]};
    // w = w1*w2 - x1*x2 - y1*y2 - z1*z2
    q[0] = q_old[0]*dq[0] - q_old[1]*dq[1] - q_old[2]*dq[2] - q_old[3]*dq[3];
    // x = w1*x2 + x1*w2 + y1*z2 - z1*y2
    q[1] = q_old[0]*dq[1] + q_old[1]*dq[0] + q_old[2]*dq[3] - q_old[3]*dq[2];
    // y = w1*y2 - x1*z2 + y1*w2 + z1*x2  
    q[2] = q_old[0]*dq[2] - q_old[1]*dq[3] + q_old[2]*dq[0] + q_old[3]*dq[1];
    // z = w1*z2 + x1*y2 - y1*x2 + z1*w2  
    q[3] = q_old[0]*dq[3] + q_old[1]*dq[2] - q_old[2]*dq[1] + q_old[3]*dq[0];
    quat_normalize(q);
}

void quat_to_euler(const float q[4], float *roll, float *pitch, float *yaw)
{
    float w = q[0], x = q[1], y = q[2], z = q[3];

    // Roll (φ)
    float sinr = 2*(w*x + y*z);
    float cosr = 1 - 2*(x*x + y*y);
    *roll = atan2f(sinr, cosr);

    // Pitch (θ)
    float sinp = 2*(w*y - z*x);
    if (sinp >= 1) sinp = 1;
    if (sinp <= -1) sinp = -1;
    *pitch = asinf(sinp);

    // Yaw (ψ)
    float siny = 2*(w*z + x*y);
    float cosy = 1 - 2*(y*y + z*z);
    *yaw = atan2f(siny, cosy);
}

void quat_to_rp_from_gravity(const float q[4], float* roll, float* pitch)
{
  float Rnb[3][3];
  quat_to_R(q, Rnb);

  // g_n = [0,0,-1] (เอาเป็น unit ก็พอ)
  // g_b = Rnb^T * g_n => g_b[i] = sum_j Rnb[j][i]*g_n[j] = -Rnb[2][i]
  float gx = -Rnb[2][0];
  float gy = -Rnb[2][1];
  float gz = -Rnb[2][2];

  // roll = atan2(gy, gz)
  *roll  = atan2f(gy, gz);

  // pitch = atan2(-gx, sqrt(gy^2+gz^2))
  *pitch = atan2f(-gx, sqrtf(gy*gy + gz*gz));
}