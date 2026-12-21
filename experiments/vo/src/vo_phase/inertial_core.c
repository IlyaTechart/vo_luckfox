/** @file inertial_core.c
 * @brief Прогноз по шести осям IMU и поправки по ориентации, высоте и скорости ортокарты.
 */
#include "inertial_core.h"
#include "../../third_party/bitcraze_ekf/kalman_core.h"

static kalmanCoreData_t state; ///< Состояние одного бортового фильтра.
static kalmanCoreParams_t params; ///< Параметры повторного прогона.

/** @brief Построить кватернион вращения из углов Эйлера. @param a Углы ZYX (roll,pitch,yaw). @param q Выход wxyz. */
static void quaternion(const float a[3],float q[4])
{
    const float r=0.5f*a[0], p=0.5f*a[1], y=0.5f*a[2];
    float cr=cosf(r), sr=sinf(r), cp=cosf(p), sp=sinf(p), cy=cosf(y), sy=sinf(y);
    q[0]=cr*cp*cy+sr*sp*sy;
    q[1]=sr*cp*cy-cr*sp*sy;
    q[2]=cr*sp*cy+sr*cp*sy;
    q[3]=cr*cp*sy-sr*sp*cy;
}

/** @brief Обновить один непосредственно наблюдаемый компонент.
 * @param k Фильтр. @param i Индекс. @param value Измерение. @param sigma СКО.
 */
static void observe(kalmanCoreData_t *k, int i, float value, float sigma)
{
    float h[KC_STATE_DIM] = {0};
    arm_matrix_instance_f32 H = {1, KC_STATE_DIM, h};
    h[i] = 1;
    kalmanCoreScalarUpdate(k,&H,value-k->S[i],sigma);
}

/** @brief Связать скорость по ортокарте с тремя компонентами скорости корпуса и ошибкой ориентации.
 * @param k Фильтр. @param axis Горизонтальная ось. @param speed Измерение в м/с. @param sigma СКО в м/с.
 */
static void velocity(kalmanCoreData_t *k, int axis, float speed, float sigma)
{
    float h[KC_STATE_DIM] = {0};
    arm_matrix_instance_f32 H = {1, KC_STATE_DIM, h};
    float pred = 0;
    const float *v = k->S + KC_STATE_PX, *r = k->R[axis];
    for (int i=0;i<3;i++) {
        h[KC_STATE_PX+i] = r[i];
        h[KC_STATE_D0+i] = v[(i+1)%3]*r[(i+2)%3]-v[(i+2)%3]*r[(i+1)%3];
        pred += r[i]*v[i];
    }
    kalmanCoreScalarUpdate(k,&H,speed-pred,sigma);
    kalmanCoreFinalize(k);
}

void inertial_seed(uint32_t ms,const float angles[3],float vx,float vy,float h)
{
    kalmanCoreDefaultParams(&params);
    params.attitudeReversion=0;
    params.procNoiseAcc_xy=params.procNoiseAcc_z=3;
    params.stdDevInitialPosition_xy=.1f;
    params.stdDevInitialVelocity=.5f;
    kalmanCoreInit(&state,&params,ms);
    quaternion(angles,state.q);
    state.isUpdated=true;
    kalmanCoreFinalize(&state);
    state.S[KC_STATE_Z]=h;
    for (int i=0;i<3;++i)
        state.S[KC_STATE_PX+i]=state.R[0][i]*vx+state.R[1][i]*vy;
}

void inertial_predict(uint32_t ms,const float acc[3],const float gyro[3])
{
    if (ms<=state.lastPredictionMs) return;
    Axis3f a={.axis={acc[0],-acc[1],-acc[2]}};
    Axis3f g={.axis={gyro[0],-gyro[1],-gyro[2]}};
    kalmanCorePredict(&state,&params,&a,&g,ms,false);
    kalmanCoreAddProcessNoise(&state,&params,ms);
    kalmanCoreFinalize(&state);
}

bool inertial_correct(const float angles[3],float h,float vx,float vy,float sigma,float xy[2])
{
    if (angles) {
        float b[4];
        quaternion(angles,b);
        const float *a=state.q;
        // Относительный кватернион conj(a)*b задаёт кратчайшую поправку вокруг осей корпуса.
        float w=a[0]*b[0]+a[1]*b[1]+a[2]*b[2]+a[3]*b[3];
        if (fabsf(w)<.01f) return false;
        for (int i=0;i<3;++i) {
            int j=(i+1)%3+1, k=(i+2)%3+1;
            float d=a[0]*b[i+1]-a[i+1]*b[0]-a[j]*b[k]+a[k]*b[j];
            observe(&state,KC_STATE_D0+i,2*d/w,.035f);
        }
        kalmanCoreFinalize(&state);
    }
    if (h>=.1f) {
        observe(&state,KC_STATE_Z,h,.5f);
        kalmanCoreFinalize(&state);
    }
    if (sigma>0) {
        velocity(&state,0,vx,sigma);
        velocity(&state,1,vy,sigma);
    }
    xy[0]=state.S[KC_STATE_X]; xy[1]=state.S[KC_STATE_Y];
    return isfinite(xy[0]) && isfinite(xy[1]);
}
