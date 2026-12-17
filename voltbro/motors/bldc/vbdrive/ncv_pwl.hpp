#pragma once
#include "ncv_snapshot.hpp"
#include <cmath>

namespace ncv {
// Native NCV coordinates, before user direction and zero. P0 and P14 have implicit X.
struct Table {
    uint16_t x[15], y[15];
    void identity() {
        for (int i=0; i<=14; ++i) x[i]=y[i]=(65535*i+7)/14;
    }
    bool valid() const {
        if (x[0] || y[0] || x[14]!=65535 || y[14]!=65535) return false;
        for (int i=1; i<=14; ++i)
            if (x[i]<=x[i-1] || y[i]<=y[i-1]) return false;
        return true;
    }
    static uint16_t interpolate(const uint16_t* a, const uint16_t* b, uint16_t v) {
        int i=0;
        while (v>a[i+1]) ++i;
        unsigned width=a[i+1]-a[i];
        return b[i]+(unsigned(v-a[i])*(b[i+1]-b[i])+width/2)/width;
    }
    uint16_t input(uint16_t v) const { return interpolate(y,x,v); }
    uint16_t output(uint16_t v) const { return interpolate(x,y,v); }
};

enum class Position { valid, unavailable, fault };

// Native shaft codes after hardware PWL. Zero anchors both ends of the turn.
struct Residual {
    static constexpr unsigned knots=60;
    static constexpr int scale=128; // 1/128 code; verified range is at most 182 codes.
    int16_t q[knots];

    float apply(uint16_t code) const {
        const unsigned phase=code*knots;
        const unsigned i=phase/65535;
        if (i==knots) return code;
        const int next=q[i+1==knots ? 0 : i+1];
        const float fraction=(phase-i*65535)*(1.f/65535);
        return code+(q[i]+fraction*(next-q[i]))/scale;
    }
};

struct Sweep {
    // Both passes share the same origin. Only the relative angle is observable.
    int32_t sum[2][360];
    uint16_t count[2][360];
    float d[360];
    int travel[2], rotor, shaft;
    uint16_t last_motor, last_output;
    bool started;
    // Keep the last pair, including a rejected sample, for post-mortem inspection.
    uint32_t frames[2];
    int step;
    uint16_t sampled_motor;
    unsigned rejected;

    bool add(int leg, uint16_t code, uint16_t motor, int gear) {
        if (gear!=10 && gear!=36) return false;
        if (started) {
            int dr=int16_t(motor-last_motor), ds=int16_t(code-last_output);
            if (std::abs(dr)>2048 || std::abs(ds)>182) return false;
            rotor+=dr;
            shaft+=ds;
            travel[leg]+=ds;
        }
        started=true;
        last_motor=motor;
        last_output=code;
        int index=((unsigned(code)*360+32768)>>16)%360;
        int error=rotor/gear-shaft;
        if (std::abs(error)>4096 || count[leg][index]>=4096) return false;
        sum[leg][index]+=error;
        ++count[leg][index];
        return true;
    }
    bool complete(int leg) const {
        if (std::abs(travel[leg])<65500 || (leg && std::abs(travel[0]+travel[1])>364)) return false;
        for (auto n:count[leg]) if (!n) return false;
        return true;
    }
    // Average each direction separately so unequal dwell times cannot bias the curve.
    bool curve() {
        if (!complete(0) || !complete(1)) return false;
        for (int i=0; i<360; ++i) {
            float a=float(sum[0][i])/count[0][i], b=float(sum[1][i])/count[1][i];
            if (std::abs(a-b)>364) return false;
            d[i]=(a+b)*.5f;
        }
        return true;
    }
    bool verified() {
        if (!curve()) return false;
        float low=d[0], high=d[0];
        for (float v:d) {
            if (v<low) low=v;
            if (v>high) high=v;
        }
        return high-low<=182; // One degree peak-to-peak, independent of the zero.
    }
    bool fit_residual(Residual& out) {
        if (!verified()) return false;
        // Triangular average of the two directions over +/-6 degrees, including the seam.
        float origin=0;
        for (unsigned j=0; j<Residual::knots; ++j) {
            float sum=0;
            for (int i=-5; i<=5; ++i)
                sum+=(6-std::abs(i))*d[(360+int(j)*6+i)%360];
            if (!j) origin=sum;
            out.q[j]=int16_t(std::round((sum-origin)*(Residual::scale/36.f)));
        }
        return true;
    }
    bool fit(Table& table) {
        if (!curve()) return false;
        table.identity();
        // Cyclic least squares with local hat functions. The seam is a shared knot.
        float c[14]{};
        for (int pass=0; pass<6; ++pass) {
            for (int j=0; j<14; ++j) {
                float dot=0, norm=0;
                for (int i=-25; i<=25; ++i) {
                    int k=(360*j+7)/14+i;
                    float u=(14*k-360*j)/360.f;
                    float w=1-std::abs(u);
                    if (w<=0) continue;
                    dot+=w*(d[(360+k)%360]-(1-w)*c[(j+(u<0?13:1))%14]);
                    norm+=w*w;
                }
                c[j]=dot/norm;
            }
        }
        for (int j=1; j<14; ++j) table.y[j]=table.x[j]+int(std::round(c[j]-c[0]));
        if (!table.valid()) return false;
        for (int i=0; i<360; ++i) {
            int code=(65536*i+180)/360;
            if (std::abs(table.output(code)-code-(d[i]-c[0]))>91) return false;
        }
        return true;
    }
};
}
