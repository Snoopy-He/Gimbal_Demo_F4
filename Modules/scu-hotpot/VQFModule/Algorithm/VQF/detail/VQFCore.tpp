#pragma once

#include "./VQFCore.hpp"

namespace VQF::detail {

template <std::floating_point Scalar>
Core<Scalar>::Core(Scalar gyrTs, Scalar accTs, Scalar magTs)
{
    coeffs.gyrTs = gyrTs;
    coeffs.accTs = accTs > 0 ? accTs : gyrTs;
    coeffs.magTs = magTs > 0 ? magTs : gyrTs;

    setup();
}

template <std::floating_point Scalar>
Core<Scalar>::Core(const Params<Scalar>& initialParams, Scalar gyrTs, Scalar accTs, Scalar magTs)
{
    params = initialParams;

    coeffs.gyrTs = gyrTs;
    coeffs.accTs = accTs > 0 ? accTs : gyrTs;
    coeffs.magTs = magTs > 0 ? magTs : gyrTs;

    setup();
}

template <std::floating_point Scalar>
void Core<Scalar>::updateGyr(const Scalar gyr[3])
{
    // rest detection
    if (params.restBiasEstEnabled || params.magDistRejectionEnabled) {
        filterVec(gyr, 3, params.restFilterTau, coeffs.gyrTs, coeffs.restGyrLpB, coeffs.restGyrLpA,
            state.restGyrLpState, state.restLastGyrLp);

        state.restLastSquaredDeviations[0] = square(gyr[0] - state.restLastGyrLp[0])
            + square(gyr[1] - state.restLastGyrLp[1]) + square(gyr[2] - state.restLastGyrLp[2]);

        Scalar biasClip = params.biasClip * Scalar(kPi / 180.0);
        if (state.restLastSquaredDeviations[0] >= square(params.restThGyr * Scalar(kPi / 180.0))
            || std::fabs(state.restLastGyrLp[0]) > biasClip || std::fabs(state.restLastGyrLp[1]) > biasClip
            || std::fabs(state.restLastGyrLp[2]) > biasClip) {
            state.restT = 0.0;
            state.restDetected = false;
        }
    }

    // remove estimated gyro bias
    Scalar gyrNoBias[3] = { gyr[0] - state.bias[0], gyr[1] - state.bias[1], gyr[2] - state.bias[2] };

    // gyroscope prediction step
    Scalar gyrNorm = norm(gyrNoBias, 3);
    Scalar angle = gyrNorm * coeffs.gyrTs;
    if (gyrNorm > std::numeric_limits<Scalar>::epsilon()) {
        Scalar c = std::cos(angle / 2);
        Scalar s = std::sin(angle / 2) / gyrNorm;
        Scalar gyrStepQuat[4] = { c, s * gyrNoBias[0], s * gyrNoBias[1], s * gyrNoBias[2] };
        quatMultiply(state.gyrQuat, gyrStepQuat, state.gyrQuat);
        normalize(state.gyrQuat, 4);
    }
}

template <std::floating_point Scalar>
void Core<Scalar>::updateAcc(const Scalar acc[3])
{
    // ignore [0 0 0] samples
    if (acc[0] == Scalar(0.0) && acc[1] == Scalar(0.0) && acc[2] == Scalar(0.0)) {
        return;
    }

    // rest detection
    if (params.restBiasEstEnabled) {
        filterVec(acc, 3, params.restFilterTau, coeffs.accTs, coeffs.restAccLpB, coeffs.restAccLpA,
            state.restAccLpState, state.restLastAccLp);

        state.restLastSquaredDeviations[1] = square(acc[0] - state.restLastAccLp[0])
            + square(acc[1] - state.restLastAccLp[1]) + square(acc[2] - state.restLastAccLp[2]);

        if (state.restLastSquaredDeviations[1] >= square(params.restThAcc)) {
            state.restT = 0.0;
            state.restDetected = false;
        } else {
            state.restT += coeffs.accTs;
            if (state.restT >= params.restMinT) {
                state.restDetected = true;
            }
        }
    }

    Scalar accEarth[3];

    // filter acc in inertial frame
    quatRotate(state.gyrQuat, acc, accEarth);
    filterVec(accEarth, 3, params.tauAcc, coeffs.accTs, coeffs.accLpB, coeffs.accLpA, state.accLpState, state.lastAccLp);

    // transform to 6D earth frame and normalize
    quatRotate(state.accQuat, state.lastAccLp, accEarth);
    normalize(accEarth, 3);

    // inclination correction
    Scalar accCorrQuat[4];
    Scalar q_w = std::sqrt((accEarth[2] + 1) / 2);
    if (q_w > Scalar(1e-6)) {
        accCorrQuat[0] = q_w;
        accCorrQuat[1] = Scalar(0.5) * accEarth[1] / q_w;
        accCorrQuat[2] = Scalar(-0.5) * accEarth[0] / q_w;
        accCorrQuat[3] = 0;
    } else {
        // to avoid numeric issues when acc is close to [0 0 -1], i.e. the correction step is close (<= 0.00011°) to 180°:
        accCorrQuat[0] = 0;
        accCorrQuat[1] = 1;
        accCorrQuat[2] = 0;
        accCorrQuat[3] = 0;
    }
    quatMultiply(accCorrQuat, state.accQuat, state.accQuat);
    normalize(state.accQuat, 4);

    // calculate correction angular rate to facilitate debugging
    state.lastAccCorrAngularRate = std::acos(accEarth[2]) / coeffs.accTs;

    // bias estimation
    if (params.motionBiasEstEnabled || params.restBiasEstEnabled) {
        Scalar biasClip = params.biasClip * Scalar(kPi / 180.0);

        Scalar accGyrQuat[4];
        Scalar R[9];
        Scalar biasLp[2];

        // get rotation matrix corresponding to accGyrQuat
        getQuat6D(accGyrQuat);
        R[0] = 1 - 2 * square(accGyrQuat[2]) - 2 * square(accGyrQuat[3]); // r11
        R[1] = 2 * (accGyrQuat[2] * accGyrQuat[1] - accGyrQuat[0] * accGyrQuat[3]); // r12
        R[2] = 2 * (accGyrQuat[0] * accGyrQuat[2] + accGyrQuat[3] * accGyrQuat[1]); // r13
        R[3] = 2 * (accGyrQuat[0] * accGyrQuat[3] + accGyrQuat[2] * accGyrQuat[1]); // r21
        R[4] = 1 - 2 * square(accGyrQuat[1]) - 2 * square(accGyrQuat[3]); // r22
        R[5] = 2 * (accGyrQuat[2] * accGyrQuat[3] - accGyrQuat[1] * accGyrQuat[0]); // r23
        R[6] = 2 * (accGyrQuat[3] * accGyrQuat[1] - accGyrQuat[0] * accGyrQuat[2]); // r31
        R[7] = 2 * (accGyrQuat[0] * accGyrQuat[1] + accGyrQuat[3] * accGyrQuat[2]); // r32
        R[8] = 1 - 2 * square(accGyrQuat[1]) - 2 * square(accGyrQuat[2]); // r33

        // calculate R*b_hat (only the x and y component, as z is not needed)
        biasLp[0] = R[0] * state.bias[0] + R[1] * state.bias[1] + R[2] * state.bias[2];
        biasLp[1] = R[3] * state.bias[0] + R[4] * state.bias[1] + R[5] * state.bias[2];

        // low-pass filter R and R*b_hat
        filterVec(R, 9, params.tauAcc, coeffs.accTs, coeffs.accLpB, coeffs.accLpA, state.motionBiasEstRLpState, R);
        filterVec(biasLp, 2, params.tauAcc, coeffs.accTs, coeffs.accLpB, coeffs.accLpA, state.motionBiasEstBiasLpState,
            biasLp);

        // set measurement error and covariance for the respective Kalman filter update
        Scalar w[3];
        Scalar e[3];
        if (state.restDetected && params.restBiasEstEnabled) {
            e[0] = state.restLastGyrLp[0] - state.bias[0];
            e[1] = state.restLastGyrLp[1] - state.bias[1];
            e[2] = state.restLastGyrLp[2] - state.bias[2];
            matrix3SetToScaledIdentity(1.0, R);
            std::fill(w, w + 3, coeffs.biasRestW);
        } else if (params.motionBiasEstEnabled) {
            e[0] = -accEarth[1] / coeffs.accTs + biasLp[0] - R[0] * state.bias[0] - R[1] * state.bias[1] - R[2] * state.bias[2];
            e[1] = accEarth[0] / coeffs.accTs + biasLp[1] - R[3] * state.bias[0] - R[4] * state.bias[1] - R[5] * state.bias[2];
            e[2] = -R[6] * state.bias[0] - R[7] * state.bias[1] - R[8] * state.bias[2];
            w[0] = coeffs.biasMotionW;
            w[1] = coeffs.biasMotionW;
            w[2] = coeffs.biasVerticalW;
        } else {
            std::fill(w, w + 3, -1); // disable update
        }

        // Kalman filter update
        // step 1: P = P + V (also increase covariance if there is no measurement update!)
        if (state.biasP[0] < coeffs.biasP0) {
            state.biasP[0] += coeffs.biasV;
        }
        if (state.biasP[4] < coeffs.biasP0) {
            state.biasP[4] += coeffs.biasV;
        }
        if (state.biasP[8] < coeffs.biasP0) {
            state.biasP[8] += coeffs.biasV;
        }
        if (w[0] >= 0) {
            // clip disagreement to -2..2 °/s
            // (this also effectively limits the harm done by the first inclination correction step)
            clip(e, 3, -biasClip, biasClip);

            // step 2: K = P R^T inv(W + R P R^T)
            Scalar K[9];
            matrix3MultiplyTpsSecond(state.biasP, R, K); // K = P R^T
            matrix3Multiply(R, K, K); // K = R P R^T
            K[0] += w[0];
            K[4] += w[1];
            K[8] += w[2]; // K = W + R P R^T
            matrix3Inv(K, K); // K = inv(W + R P R^T)
            matrix3MultiplyTpsFirst(R, K, K); // K = R^T inv(W + R P R^T)
            matrix3Multiply(state.biasP, K, K); // K = P R^T inv(W + R P R^T)

            // step 3: bias = bias + K (y - R bias) = bias + K e
            state.bias[0] += K[0] * e[0] + K[1] * e[1] + K[2] * e[2];
            state.bias[1] += K[3] * e[0] + K[4] * e[1] + K[5] * e[2];
            state.bias[2] += K[6] * e[0] + K[7] * e[1] + K[8] * e[2];

            // step 4: P = P - K R P
            matrix3Multiply(K, R, K); // K = K R
            matrix3Multiply(K, state.biasP, K); // K = K R P
            for (size_t i = 0; i < 9; i++) {
                state.biasP[i] -= K[i];
            }

            // clip bias estimate to -2..2 °/s
            clip(state.bias, 3, -biasClip, biasClip);
        }
    }
}

template <std::floating_point Scalar>
void Core<Scalar>::updateMag(const Scalar mag[3])
{
    // ignore [0 0 0] samples
    if (mag[0] == Scalar(0.0) && mag[1] == Scalar(0.0) && mag[2] == Scalar(0.0)) {
        return;
    }

    Scalar magEarth[3];

    // bring magnetometer measurement into 6D earth frame
    Scalar accGyrQuat[4];
    getQuat6D(accGyrQuat);
    quatRotate(accGyrQuat, mag, magEarth);

    if (params.magDistRejectionEnabled) {
        state.magNormDip[0] = norm(magEarth, 3);
        state.magNormDip[1] = -std::asin(magEarth[2] / state.magNormDip[0]);

        if (params.magCurrentTau > 0) {
            filterVec(state.magNormDip, 2, params.magCurrentTau, coeffs.magTs, coeffs.magNormDipLpB,
                coeffs.magNormDipLpA, state.magNormDipLpState, state.magNormDip);
        }

        // magnetic disturbance detection
        if (std::fabs(state.magNormDip[0] - state.magRefNorm) < params.magNormTh * state.magRefNorm
            && std::fabs(state.magNormDip[1] - state.magRefDip) < params.magDipTh * Scalar(kPi / 180.0)) {
            state.magUndisturbedT += coeffs.magTs;
            if (state.magUndisturbedT >= params.magMinUndisturbedTime) {
                state.magDistDetected = false;
                state.magRefNorm += coeffs.kMagRef * (state.magNormDip[0] - state.magRefNorm);
                state.magRefDip += coeffs.kMagRef * (state.magNormDip[1] - state.magRefDip);
            }
        } else {
            state.magUndisturbedT = 0.0;
            state.magDistDetected = true;
        }

        // new magnetic field acceptance
        if (std::fabs(state.magNormDip[0] - state.magCandidateNorm) < params.magNormTh * state.magCandidateNorm
            && std::fabs(state.magNormDip[1] - state.magCandidateDip) < params.magDipTh * Scalar(kPi / 180.0)) {
            if (norm(state.restLastGyrLp, 3) >= params.magNewMinGyr * Scalar(kPi / 180.0)) {
                state.magCandidateT += coeffs.magTs;
            }
            state.magCandidateNorm += coeffs.kMagRef * (state.magNormDip[0] - state.magCandidateNorm);
            state.magCandidateDip += coeffs.kMagRef * (state.magNormDip[1] - state.magCandidateDip);

            if (state.magDistDetected && (state.magCandidateT >= params.magNewTime || (state.magRefNorm == Scalar(0.0) && state.magCandidateT >= params.magNewFirstTime))) {
                state.magRefNorm = state.magCandidateNorm;
                state.magRefDip = state.magCandidateDip;
                state.magDistDetected = false;
                state.magUndisturbedT = params.magMinUndisturbedTime;
            }
        } else {
            state.magCandidateT = 0.0;
            state.magCandidateNorm = state.magNormDip[0];
            state.magCandidateDip = state.magNormDip[1];
        }
    }

    // calculate disagreement angle based on current magnetometer measurement
    state.lastMagDisAngle = std::atan2(magEarth[0], magEarth[1]) - state.delta;

    // make sure the disagreement angle is in the range [-pi, pi]
    if (state.lastMagDisAngle > Scalar(kPi)) {
        state.lastMagDisAngle -= Scalar(2 * kPi);
    } else if (state.lastMagDisAngle < Scalar(-kPi)) {
        state.lastMagDisAngle += Scalar(2 * kPi);
    }

    Scalar k = coeffs.kMag;

    if (params.magDistRejectionEnabled) {
        // magnetic disturbance rejection
        if (state.magDistDetected) {
            if (state.magRejectT <= params.magMaxRejectionTime) {
                state.magRejectT += coeffs.magTs;
                k = 0;
            } else {
                k /= params.magRejectionFactor;
            }
        } else {
            state.magRejectT = (std::max)(state.magRejectT - params.magRejectionFactor * coeffs.magTs, Scalar(0.0));
        }
    }

    // ensure fast initial convergence
    if (state.kMagInit != Scalar(0.0)) {
        // make sure that the gain k is at least 1/N, N=1,2,3,... in the first few samples
        if (k < state.kMagInit) {
            k = state.kMagInit;
        }

        // iterative expression to calculate 1/N
        state.kMagInit = state.kMagInit / (state.kMagInit + 1);

        // disable if t > tauMag
        if (state.kMagInit * params.tauMag < coeffs.magTs) {
            state.kMagInit = 0.0;
        }
    }

    // first-order filter step
    state.delta += k * state.lastMagDisAngle;
    // calculate correction angular rate to facilitate debugging
    state.lastMagCorrAngularRate = k * state.lastMagDisAngle / coeffs.magTs;

    // make sure delta is in the range [-pi, pi]
    if (state.delta > Scalar(kPi)) {
        state.delta -= Scalar(2 * kPi);
    } else if (state.delta < Scalar(-kPi)) {
        state.delta += Scalar(2 * kPi);
    }
}

template <std::floating_point Scalar>
void Core<Scalar>::update(const Scalar gyr[3], const Scalar acc[3])
{
    updateGyr(gyr);
    updateAcc(acc);
}

template <std::floating_point Scalar>
void Core<Scalar>::update(const Scalar gyr[3], const Scalar acc[3], const Scalar mag[3])
{
    updateGyr(gyr);
    updateAcc(acc);
    updateMag(mag);
}

template <std::floating_point Scalar>
void Core<Scalar>::updateBatch(const Scalar gyr[], const Scalar acc[], const Scalar mag[], size_t N,
    Scalar out6D[], Scalar out9D[], Scalar outDelta[], Scalar outBias[],
    Scalar outBiasSigma[], bool outRest[], bool outMagDist[])
{
    for (size_t i = 0; i < N; i++) {
        if (mag) {
            update(gyr + 3 * i, acc + 3 * i, mag + 3 * i);
        } else {
            update(gyr + 3 * i, acc + 3 * i);
        }
        if (out6D) {
            getQuat6D(out6D + 4 * i);
        }
        if (out9D) {
            getQuat9D(out9D + 4 * i);
        }
        if (outDelta) {
            outDelta[i] = state.delta;
        }
        if (outBias) {
            std::copy(state.bias, state.bias + 3, outBias + 3 * i);
        }
        if (outBiasSigma) {
            outBiasSigma[i] = getBiasEstimate(0);
        }
        if (outRest) {
            outRest[i] = state.restDetected;
        }
        if (outMagDist) {
            outMagDist[i] = state.magDistDetected;
        }
    }
}

template <std::floating_point Scalar>
void Core<Scalar>::getQuat3D(Scalar out[4]) const
{
    std::copy(state.gyrQuat, state.gyrQuat + 4, out);
}

template <std::floating_point Scalar>
void Core<Scalar>::getQuat6D(Scalar out[4]) const
{
    quatMultiply(state.accQuat, state.gyrQuat, out);
}

template <std::floating_point Scalar>
void Core<Scalar>::getQuat9D(Scalar out[4]) const
{
    quatMultiply(state.accQuat, state.gyrQuat, out);
    quatApplyDelta(out, state.delta, out);
}

template <std::floating_point Scalar>
void Core<Scalar>::getFilteredAcc6D(Scalar out[3]) const
{
    quatRotate(state.accQuat, state.lastAccLp, out);
}

template <std::floating_point Scalar>
Scalar Core<Scalar>::getDelta() const
{
    return state.delta;
}

template <std::floating_point Scalar>
Scalar Core<Scalar>::getBiasEstimate(Scalar out[3]) const
{
    if (out) {
        std::copy(state.bias, state.bias + 3, out);
    }
    // use largest absolute row sum as upper bound estimate for largest eigenvalue (Gershgorin circle theorem)
    // and clip output to biasSigmaInit
    Scalar sum1 = std::fabs(state.biasP[0]) + std::fabs(state.biasP[1]) + std::fabs(state.biasP[2]);
    Scalar sum2 = std::fabs(state.biasP[3]) + std::fabs(state.biasP[4]) + std::fabs(state.biasP[5]);
    Scalar sum3 = std::fabs(state.biasP[6]) + std::fabs(state.biasP[7]) + std::fabs(state.biasP[8]);
    Scalar P = (std::min)((std::max)((std::max)(sum1, sum2), sum3), coeffs.biasP0);
    // convert standard deviation from 0.01deg to rad
    return std::sqrt(P) * Scalar(kPi / 100.0 / 180.0);
}

template <std::floating_point Scalar>
void Core<Scalar>::setBiasEstimate(Scalar bias[3], Scalar sigma)
{
    std::copy(bias, bias + 3, state.bias);
    if (sigma > 0) {
        Scalar P = square(sigma * Scalar(180.0 * 100.0 / kPi));
        matrix3SetToScaledIdentity(P, state.biasP);
    }
}

template <std::floating_point Scalar>
bool Core<Scalar>::getRestDetected() const
{
    return state.restDetected;
}

template <std::floating_point Scalar>
bool Core<Scalar>::getMagDistDetected() const
{
    return state.magDistDetected;
}

template <std::floating_point Scalar>
void Core<Scalar>::getRelativeRestDeviations(Scalar out[2]) const
{
    out[0] = std::sqrt(state.restLastSquaredDeviations[0]) / (params.restThGyr * Scalar(kPi / 180.0));
    out[1] = std::sqrt(state.restLastSquaredDeviations[1]) / params.restThAcc;
}

template <std::floating_point Scalar>
Scalar Core<Scalar>::getMagRefNorm() const
{
    return state.magRefNorm;
}

template <std::floating_point Scalar>
Scalar Core<Scalar>::getMagRefDip() const
{
    return state.magRefDip;
}

template <std::floating_point Scalar>
void Core<Scalar>::setMagRef(Scalar norm, Scalar dip)
{
    state.magRefNorm = norm;
    state.magRefDip = dip;
}

template <std::floating_point Scalar>
void Core<Scalar>::setMotionBiasEstEnabled(bool enabled)
{
    if (params.motionBiasEstEnabled == enabled) {
        return;
    }
    params.motionBiasEstEnabled = enabled;
    std::fill(state.motionBiasEstRLpState, state.motionBiasEstRLpState + 9 * 2, std::numeric_limits<Scalar>::quiet_NaN());
    std::fill(state.motionBiasEstBiasLpState, state.motionBiasEstBiasLpState + 2 * 2, std::numeric_limits<Scalar>::quiet_NaN());
}

template <std::floating_point Scalar>
void Core<Scalar>::setRestBiasEstEnabled(bool enabled)
{
    if (params.restBiasEstEnabled == enabled) {
        return;
    }
    params.restBiasEstEnabled = enabled;
    state.restDetected = false;
    std::fill(state.restLastSquaredDeviations, state.restLastSquaredDeviations + 2, 0.0);
    state.restT = 0.0;
    std::fill(state.restLastGyrLp, state.restLastGyrLp + 3, 0.0);
    std::fill(state.restGyrLpState, state.restGyrLpState + 3 * 2, std::numeric_limits<Scalar>::quiet_NaN());
    std::fill(state.restLastAccLp, state.restLastAccLp + 3, 0.0);
    std::fill(state.restAccLpState, state.restAccLpState + 3 * 2, std::numeric_limits<Scalar>::quiet_NaN());
}

template <std::floating_point Scalar>
void Core<Scalar>::setMagDistRejectionEnabled(bool enabled)
{
    if (params.magDistRejectionEnabled == enabled) {
        return;
    }
    params.magDistRejectionEnabled = enabled;
    state.magDistDetected = true;
    state.magRefNorm = 0.0;
    state.magRefDip = 0.0;
    state.magUndisturbedT = 0.0;
    state.magRejectT = params.magMaxRejectionTime;
    state.magCandidateNorm = -1.0;
    state.magCandidateDip = 0.0;
    state.magCandidateT = 0.0;
    std::fill(state.magNormDipLpState, state.magNormDipLpState + 2 * 2, std::numeric_limits<Scalar>::quiet_NaN());
}

template <std::floating_point Scalar>
void Core<Scalar>::setTauAcc(Scalar tauAcc)
{
    if (params.tauAcc == tauAcc) {
        return;
    }
    params.tauAcc = tauAcc;
    double newB[3];
    double newA[3];

    filterCoeffs(params.tauAcc, coeffs.accTs, newB, newA);
    filterAdaptStateForCoeffChange(state.lastAccLp, 3, coeffs.accLpB, coeffs.accLpA, newB, newA, state.accLpState);

    // For R and biasLP, the last value is not saved in the state.
    // Since b0 is small (at reasonable settings), the last output is close to state[0].
    Scalar R[9];
    for (size_t i = 0; i < 9; i++) {
        R[i] = state.motionBiasEstRLpState[2 * i];
    }
    filterAdaptStateForCoeffChange(R, 9, coeffs.accLpB, coeffs.accLpA, newB, newA, state.motionBiasEstRLpState);
    Scalar biasLp[2];
    for (size_t i = 0; i < 2; i++) {
        biasLp[i] = state.motionBiasEstBiasLpState[2 * i];
    }
    filterAdaptStateForCoeffChange(biasLp, 2, coeffs.accLpB, coeffs.accLpA, newB, newA, state.motionBiasEstBiasLpState);

    std::copy(newB, newB + 3, coeffs.accLpB);
    std::copy(newA, newA + 2, coeffs.accLpA);
}

template <std::floating_point Scalar>
void Core<Scalar>::setTauMag(Scalar tauMag)
{
    params.tauMag = tauMag;
    coeffs.kMag = gainFromTau(params.tauMag, coeffs.magTs);
}

template <std::floating_point Scalar>
void Core<Scalar>::setRestDetectionThresholds(Scalar thGyr, Scalar thAcc)
{
    params.restThGyr = thGyr;
    params.restThAcc = thAcc;
}

template <std::floating_point Scalar>
const Params<Scalar>& Core<Scalar>::getParams() const
{
    return params;
}

template <std::floating_point Scalar>
const Coefficients<Scalar>& Core<Scalar>::getCoeffs() const
{
    return coeffs;
}

template <std::floating_point Scalar>
const State<Scalar>& Core<Scalar>::getState() const
{
    return state;
}

template <std::floating_point Scalar>
void Core<Scalar>::setState(const State<Scalar>& new_state)
{
    state = new_state;
}

template <std::floating_point Scalar>
void Core<Scalar>::resetState()
{
    quatSetToIdentity(state.gyrQuat);
    quatSetToIdentity(state.accQuat);
    state.delta = 0.0;

    state.restDetected = false;
    state.magDistDetected = true;

    std::fill(state.lastAccLp, state.lastAccLp + 3, 0);
    std::fill(state.accLpState, state.accLpState + 3 * 2, std::numeric_limits<Scalar>::quiet_NaN());
    state.lastAccCorrAngularRate = 0.0;

    state.kMagInit = 1.0;
    state.lastMagDisAngle = 0.0;
    state.lastMagCorrAngularRate = 0.0;

    std::fill(state.bias, state.bias + 3, 0);
    matrix3SetToScaledIdentity(coeffs.biasP0, state.biasP);

    std::fill(state.motionBiasEstRLpState, state.motionBiasEstRLpState + 9 * 2, std::numeric_limits<Scalar>::quiet_NaN());
    std::fill(state.motionBiasEstBiasLpState, state.motionBiasEstBiasLpState + 2 * 2, std::numeric_limits<Scalar>::quiet_NaN());

    std::fill(state.restLastSquaredDeviations, state.restLastSquaredDeviations + 2, 0.0);
    state.restT = 0.0;
    std::fill(state.restLastGyrLp, state.restLastGyrLp + 3, 0.0);
    std::fill(state.restGyrLpState, state.restGyrLpState + 3 * 2, std::numeric_limits<Scalar>::quiet_NaN());
    std::fill(state.restLastAccLp, state.restLastAccLp + 3, 0.0);
    std::fill(state.restAccLpState, state.restAccLpState + 3 * 2, std::numeric_limits<Scalar>::quiet_NaN());

    state.magRefNorm = 0.0;
    state.magRefDip = 0.0;
    state.magUndisturbedT = 0.0;
    state.magRejectT = params.magMaxRejectionTime;
    state.magCandidateNorm = -1.0;
    state.magCandidateDip = 0.0;
    state.magCandidateT = 0.0;
    std::fill(state.magNormDip, state.magNormDip + 2, 0);
    std::fill(state.magNormDipLpState, state.magNormDipLpState + 2 * 2, std::numeric_limits<Scalar>::quiet_NaN());
}

template <std::floating_point Scalar>
void Core<Scalar>::quatMultiply(const Scalar q1[4], const Scalar q2[4], Scalar out[4])
{
    Scalar w = q1[0] * q2[0] - q1[1] * q2[1] - q1[2] * q2[2] - q1[3] * q2[3];
    Scalar x = q1[0] * q2[1] + q1[1] * q2[0] + q1[2] * q2[3] - q1[3] * q2[2];
    Scalar y = q1[0] * q2[2] - q1[1] * q2[3] + q1[2] * q2[0] + q1[3] * q2[1];
    Scalar z = q1[0] * q2[3] + q1[1] * q2[2] - q1[2] * q2[1] + q1[3] * q2[0];
    out[0] = w;
    out[1] = x;
    out[2] = y;
    out[3] = z;
}

template <std::floating_point Scalar>
void Core<Scalar>::quatConj(const Scalar q[4], Scalar out[4])
{
    Scalar w = q[0];
    Scalar x = -q[1];
    Scalar y = -q[2];
    Scalar z = -q[3];
    out[0] = w;
    out[1] = x;
    out[2] = y;
    out[3] = z;
}

template <std::floating_point Scalar>
void Core<Scalar>::quatSetToIdentity(Scalar out[4])
{
    out[0] = 1;
    out[1] = 0;
    out[2] = 0;
    out[3] = 0;
}

template <std::floating_point Scalar>
void Core<Scalar>::quatApplyDelta(Scalar q[4], Scalar delta, Scalar out[4])
{
    // out = quatMultiply([cos(delta/2), 0, 0, sin(delta/2)], q)
    Scalar c = std::cos(delta / 2);
    Scalar s = std::sin(delta / 2);
    Scalar w = c * q[0] - s * q[3];
    Scalar x = c * q[1] - s * q[2];
    Scalar y = c * q[2] + s * q[1];
    Scalar z = c * q[3] + s * q[0];
    out[0] = w;
    out[1] = x;
    out[2] = y;
    out[3] = z;
}

template <std::floating_point Scalar>
void Core<Scalar>::quatRotate(const Scalar q[4], const Scalar v[3], Scalar out[3])
{
    Scalar x = (1 - 2 * q[2] * q[2] - 2 * q[3] * q[3]) * v[0] + 2 * v[1] * (q[2] * q[1] - q[0] * q[3]) + 2 * v[2] * (q[0] * q[2] + q[3] * q[1]);
    Scalar y = 2 * v[0] * (q[0] * q[3] + q[2] * q[1]) + v[1] * (1 - 2 * q[1] * q[1] - 2 * q[3] * q[3]) + 2 * v[2] * (q[2] * q[3] - q[1] * q[0]);
    Scalar z = 2 * v[0] * (q[3] * q[1] - q[0] * q[2]) + 2 * v[1] * (q[0] * q[1] + q[3] * q[2]) + v[2] * (1 - 2 * q[1] * q[1] - 2 * q[2] * q[2]);
    out[0] = x;
    out[1] = y;
    out[2] = z;
}

template <std::floating_point Scalar>
Scalar Core<Scalar>::norm(const Scalar vec[], size_t N)
{
    Scalar s = 0;
    for (size_t i = 0; i < N; i++) {
        s += vec[i] * vec[i];
    }
    return std::sqrt(s);
}

template <std::floating_point Scalar>
void Core<Scalar>::normalize(Scalar vec[], size_t N)
{
    Scalar n = norm(vec, N);
    if (n < std::numeric_limits<Scalar>::epsilon()) {
        return;
    }
    for (size_t i = 0; i < N; i++) {
        vec[i] /= n;
    }
}

template <std::floating_point Scalar>
void Core<Scalar>::clip(Scalar vec[], size_t N, Scalar min, Scalar max)
{
    for (size_t i = 0; i < N; i++) {
        if (vec[i] < min) {
            vec[i] = min;
        } else if (vec[i] > max) {
            vec[i] = max;
        }
    }
}

template <std::floating_point Scalar>
Scalar Core<Scalar>::gainFromTau(Scalar tau, Scalar Ts)
{
    if (tau < Scalar(0.0)) {
        return 0; // k=0 for negative tau (disable update)
    } else if (tau == Scalar(0.0)) {
        return 1; // k=1 for tau=0
    } else {
        return 1 - std::exp(-Ts / tau); // fc = 1/(2*pi*tau)
    }
}

template <std::floating_point Scalar>
void Core<Scalar>::filterCoeffs(Scalar tau, Scalar Ts, double outB[3], double outA[2])
{
    // disable filter and use direct passthrough when tau < Ts/2 to avoid instability
    // (this corresponds to fc exceeding 90% of the Nyquist frequency)
    if (tau < Ts / 2) {
        outB[0] = 1;
        outB[1] = 0;
        outB[2] = 0;
        outA[0] = 0;
        outA[1] = 0;
        return;
    }

    // second order Butterworth filter based on https://stackoverflow.com/a/52764064
    double fc = (kSqrt2 / (2.0 * kPi)) / double(tau); // time constant of dampened, non-oscillating part of step response
    double C = std::tan(kPi * fc * double(Ts));
    double D = C * C + std::sqrt(2) * C + 1;
    double b0 = C * C / D;
    outB[0] = b0;
    outB[1] = 2 * b0;
    outB[2] = b0;
    // a0 = 1.0
    outA[0] = 2 * (C * C - 1) / D; // a1
    outA[1] = (1 - std::sqrt(2) * C + C * C) / D; // a2
}

template <std::floating_point Scalar>
void Core<Scalar>::filterInitialState(Scalar x0, const double b[3], const double a[2], double out[2])
{
    // initial state for steady state (equivalent to scipy.signal.lfilter_zi, obtained by setting y=x=x0 in the filter
    // update equation)
    out[0] = double(x0) * (1 - b[0]);
    out[1] = double(x0) * (b[2] - a[1]);
}

template <std::floating_point Scalar>
void Core<Scalar>::filterAdaptStateForCoeffChange(Scalar last_y[], size_t N, const double b_old[3],
    const double a_old[2], const double b_new[3],
    const double a_new[2], double state[])
{
    if (std::isnan(state[0])) {
        return;
    }
    for (size_t i = 0; i < N; i++) {
        state[0 + 2 * i] = state[0 + 2 * i] + (b_old[0] - b_new[0]) * double(last_y[i]);
        state[1 + 2 * i] = state[1 + 2 * i] + (b_old[1] - b_new[1] - a_old[0] + a_new[0]) * double(last_y[i]);
    }
}

template <std::floating_point Scalar>
Scalar Core<Scalar>::filterStep(Scalar x, const double b[3], const double a[2], double state[2])
{
    // difference equations based on scipy.signal.lfilter documentation
    // assumes that a0 == 1.0
    double y = b[0] * double(x) + state[0];
    state[0] = b[1] * double(x) - a[0] * y + state[1];
    state[1] = b[2] * double(x) - a[1] * y;
    return y;
}

template <std::floating_point Scalar>
void Core<Scalar>::filterVec(const Scalar x[], size_t N, Scalar tau, Scalar Ts, const double b[3],
    const double a[2], double state[], Scalar out[])
{
    // to avoid depending on a single sample, average the first samples (for duration tau)
    // and then use this average to calculate the filter initial state
    if (std::isnan(state[0])) { // initialization phase
        if (std::isnan(state[1])) { // first sample
            state[1] = 0; // state[1] is used to store the sample count
            for (size_t i = 0; i < N; i++) {
                state[2 + i] = 0; // state[2+i] is used to store the sum
            }
        }
        state[1]++;
        for (size_t i = 0; i < N; i++) {
            state[2 + i] += double(x[i]);
            out[i] = state[2 + i] / state[1];
        }
        if (Scalar(state[1]) * Ts >= tau) {
            for (size_t i = 0; i < N; i++) {
                filterInitialState(out[i], b, a, state + 2 * i);
            }
        }
        return;
    }

    for (size_t i = 0; i < N; i++) {
        out[i] = filterStep(x[i], b, a, state + 2 * i);
    }
}

template <std::floating_point Scalar>
void Core<Scalar>::matrix3SetToScaledIdentity(Scalar scale, Scalar out[9])
{
    out[0] = scale;
    out[1] = 0.0;
    out[2] = 0.0;
    out[3] = 0.0;
    out[4] = scale;
    out[5] = 0.0;
    out[6] = 0.0;
    out[7] = 0.0;
    out[8] = scale;
}

template <std::floating_point Scalar>
void Core<Scalar>::matrix3Multiply(const Scalar in1[9], const Scalar in2[9], Scalar out[9])
{
    Scalar tmp[9];
    tmp[0] = in1[0] * in2[0] + in1[1] * in2[3] + in1[2] * in2[6];
    tmp[1] = in1[0] * in2[1] + in1[1] * in2[4] + in1[2] * in2[7];
    tmp[2] = in1[0] * in2[2] + in1[1] * in2[5] + in1[2] * in2[8];
    tmp[3] = in1[3] * in2[0] + in1[4] * in2[3] + in1[5] * in2[6];
    tmp[4] = in1[3] * in2[1] + in1[4] * in2[4] + in1[5] * in2[7];
    tmp[5] = in1[3] * in2[2] + in1[4] * in2[5] + in1[5] * in2[8];
    tmp[6] = in1[6] * in2[0] + in1[7] * in2[3] + in1[8] * in2[6];
    tmp[7] = in1[6] * in2[1] + in1[7] * in2[4] + in1[8] * in2[7];
    tmp[8] = in1[6] * in2[2] + in1[7] * in2[5] + in1[8] * in2[8];
    std::copy(tmp, tmp + 9, out);
}

template <std::floating_point Scalar>
void Core<Scalar>::matrix3MultiplyTpsFirst(const Scalar in1[9], const Scalar in2[9], Scalar out[9])
{
    Scalar tmp[9];
    tmp[0] = in1[0] * in2[0] + in1[3] * in2[3] + in1[6] * in2[6];
    tmp[1] = in1[0] * in2[1] + in1[3] * in2[4] + in1[6] * in2[7];
    tmp[2] = in1[0] * in2[2] + in1[3] * in2[5] + in1[6] * in2[8];
    tmp[3] = in1[1] * in2[0] + in1[4] * in2[3] + in1[7] * in2[6];
    tmp[4] = in1[1] * in2[1] + in1[4] * in2[4] + in1[7] * in2[7];
    tmp[5] = in1[1] * in2[2] + in1[4] * in2[5] + in1[7] * in2[8];
    tmp[6] = in1[2] * in2[0] + in1[5] * in2[3] + in1[8] * in2[6];
    tmp[7] = in1[2] * in2[1] + in1[5] * in2[4] + in1[8] * in2[7];
    tmp[8] = in1[2] * in2[2] + in1[5] * in2[5] + in1[8] * in2[8];
    std::copy(tmp, tmp + 9, out);
}

template <std::floating_point Scalar>
void Core<Scalar>::matrix3MultiplyTpsSecond(const Scalar in1[9], const Scalar in2[9], Scalar out[9])
{
    Scalar tmp[9];
    tmp[0] = in1[0] * in2[0] + in1[1] * in2[1] + in1[2] * in2[2];
    tmp[1] = in1[0] * in2[3] + in1[1] * in2[4] + in1[2] * in2[5];
    tmp[2] = in1[0] * in2[6] + in1[1] * in2[7] + in1[2] * in2[8];
    tmp[3] = in1[3] * in2[0] + in1[4] * in2[1] + in1[5] * in2[2];
    tmp[4] = in1[3] * in2[3] + in1[4] * in2[4] + in1[5] * in2[5];
    tmp[5] = in1[3] * in2[6] + in1[4] * in2[7] + in1[5] * in2[8];
    tmp[6] = in1[6] * in2[0] + in1[7] * in2[1] + in1[8] * in2[2];
    tmp[7] = in1[6] * in2[3] + in1[7] * in2[4] + in1[8] * in2[5];
    tmp[8] = in1[6] * in2[6] + in1[7] * in2[7] + in1[8] * in2[8];
    std::copy(tmp, tmp + 9, out);
}

template <std::floating_point Scalar>
bool Core<Scalar>::matrix3Inv(const Scalar in[9], Scalar out[9])
{
    // in = [a b c; d e f; g h i]
    double A = double(in[4] * in[8] - in[5] * in[7]); // (e*i - f*h)
    double D = double(in[2] * in[7] - in[1] * in[8]); // -(b*i - c*h)
    double G = double(in[1] * in[5] - in[2] * in[4]); // (b*f - c*e)
    double B = double(in[5] * in[6] - in[3] * in[8]); // -(d*i - f*g)
    double E = double(in[0] * in[8] - in[2] * in[6]); // (a*i - c*g)
    double H = double(in[2] * in[3] - in[0] * in[5]); // -(a*f - c*d)
    double C = double(in[3] * in[7] - in[4] * in[6]); // (d*h - e*g)
    double F = double(in[1] * in[6] - in[0] * in[7]); // -(a*h - b*g)
    double I = double(in[0] * in[4] - in[1] * in[3]); // (a*e - b*d)

    double det = double(in[0]) * A + double(in[1]) * B + double(in[2]) * C; // a*A + b*B + c*C;

    if (det >= double(-std::numeric_limits<Scalar>::epsilon()) && det <= double(std::numeric_limits<Scalar>::epsilon())) {
        std::fill(out, out + 9, 0);
        return false;
    }

    // out = [A D G; B E H; C F I]/det
    out[0] = A / det;
    out[1] = D / det;
    out[2] = G / det;
    out[3] = B / det;
    out[4] = E / det;
    out[5] = H / det;
    out[6] = C / det;
    out[7] = F / det;
    out[8] = I / det;

    return true;
}

template <std::floating_point Scalar>
void Core<Scalar>::setup()
{
    filterCoeffs(params.tauAcc, coeffs.accTs, coeffs.accLpB, coeffs.accLpA);

    coeffs.kMag = gainFromTau(params.tauMag, coeffs.magTs);

    coeffs.biasP0 = square(params.biasSigmaInit * Scalar(100.0));
    // the system noise increases the variance from 0 to (0.1 °/s)^2 in biasForgettingTime seconds
    coeffs.biasV = square(0.1 * 100.0) * coeffs.accTs / params.biasForgettingTime;

    Scalar pMotion = square(params.biasSigmaMotion * Scalar(100.0));
    coeffs.biasMotionW = square(pMotion) / coeffs.biasV + pMotion;
    coeffs.biasVerticalW = coeffs.biasMotionW / (std::max)(params.biasVerticalForgettingFactor, Scalar(1e-10));

    Scalar pRest = square(params.biasSigmaRest * Scalar(100.0));
    coeffs.biasRestW = square(pRest) / coeffs.biasV + pRest;

    filterCoeffs(params.restFilterTau, coeffs.gyrTs, coeffs.restGyrLpB, coeffs.restGyrLpA);
    filterCoeffs(params.restFilterTau, coeffs.accTs, coeffs.restAccLpB, coeffs.restAccLpA);

    coeffs.kMagRef = gainFromTau(params.magRefTau, coeffs.magTs);
    if (params.magCurrentTau > 0) {
        filterCoeffs(params.magCurrentTau, coeffs.magTs, coeffs.magNormDipLpB, coeffs.magNormDipLpA);
    } else {
        std::fill(coeffs.magNormDipLpB, coeffs.magNormDipLpB + 3, std::numeric_limits<Scalar>::quiet_NaN());
        std::fill(coeffs.magNormDipLpA, coeffs.magNormDipLpA + 2, std::numeric_limits<Scalar>::quiet_NaN());
    }

    resetState();
}

}  // namespace VQF::detail
