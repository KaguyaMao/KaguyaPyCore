// Same masses, pivots and initial geometry as planar_probe sharedWorld. This
// independent maximal-planar oracle is paired with implicit_bullet_probe.cpp
// for installed Bullet state/collider/reaction validation.
#include "implicit_planar.h"
#include <cstdio>
#include <string>
using namespace implicit_planar;
static World configuredWorld() {
    World world;
#ifdef IMPLICIT_ACTIVE_CONTACT
    world.activeContactDerivative = true;
#endif
#ifdef IMPLICIT_MOMENTUM
    world.momentum=true;
#endif
#ifdef IMPLICIT_DISSIPATIVE
    world.radialDissipation=true;
#endif
#ifdef IMPLICIT_END_DAMPING
    world.endpointDamping=true;
#endif
    return world;
}
static void run(bool loaded,bool baseCapture,bool discrete,bool requireAngular=false) {
    auto world=configuredWorld();world.support=loaded;world.gravity=loaded ? -9.81 : 0;
    world.discrete=discrete;
    world.bodies={{1000,200,{}},{100,10,{0,-.7,0}},{100,10,{0,.7,0}},{200,20,{}},{50,1./3,{}}};
    world.captures={{1,2,{0,.7},{0,-.7}},{1,3,{0,.7},{0,0}},{2,4,{0,-.7},{0,0}}};
    if(baseCapture)world.captures.push_back({0,4,{0,0},{0,0}});
    if(!loaded)world.bodies[4].v={1.5/50,-.7/50,0};
    double gap=0,gain=0,stepGain=0,residual=0,support=0,penetration=0,rotation=0,workError=0,lawError=0,displacementError=0,momentumError=0,angularError=0;
    auto momentum=[&](){Vec value{};for(const auto& b:world.bodies){value[0]+=b.mass*b.v[0];value[1]+=b.mass*b.v[1];value[2]+=b.inertia*b.v[2]+b.mass*(b.q[0]*b.v[1]-b.q[1]*b.v[0]);}return value;};
    const auto initialMomentum=momentum();
    double totalEndpointAngular=0,totalAngularDefect=0;
    int iterations=0;const double initial=world.energy();
    for(int step=0;step<60;++step){const double before=world.energy();world.step(1./60);
        gain=std::max(gain,world.energy()-initial);stepGain=std::max(stepGain,world.energy()-before);
        residual=std::max(residual,world.residual);iterations=std::max(iterations,world.iterations);support+=world.normalImpulse;
        workError=std::max(workError,world.workBalanceError);lawError=std::max(lawError,world.constitutiveError);displacementError=std::max(displacementError,world.displacementError);
        totalEndpointAngular+=world.endpointAngularImpulse;totalAngularDefect+=world.angularBalanceError;
        for(const auto& c:world.captures){const auto a=point(world.bodies[c.a],c.pa),b=point(world.bodies[c.b],c.pb);gap=std::max(gap,std::hypot(a.y-b.y,a.z-b.z));}
        if(loaded)for(int i=0;i<4;++i)penetration=std::max(penetration,world.floor-point(world.bodies[4],world.corner(i)).y);
        for(const auto& b:world.bodies)rotation=std::max(rotation,std::abs(b.q[2]));
        if(!loaded){const auto now=momentum();momentumError=std::max(momentumError,std::hypot(now[0]-initialMomentum[0],now[1]-initialMomentum[1]));angularError=std::max(angularError,std::abs(now[2]-initialMomentum[2]));}
    }
    std::printf("implicit_planar hz=60 steps=60 maxIterations=20 loaded=%d baseCapture=%d discrete=%d gapM=%.12g gainJ=%.12g stepGainJ=%.12g residualMps=%.12g supportNs=%.12g penetrationM=%.12g rotationRad=%.12g usedIterations=%d workBalanceErrorJ=%.12g impulseLawErrorNs=%.12g displacementErrorM=%.12g\n",
        int(loaded),int(baseCapture),int(discrete),gap,gain,stepGain,residual,support,penetration,rotation,iterations,workError,lawError,displacementError);
    if(!loaded)std::printf("implicit_planar_momentum linearErrorNs=%.12g angularErrorKgM2ps=%.12g endpointAngularImpulse=%.12g angularBalanceDefect=%.12g\n",momentumError,angularError,totalEndpointAngular,totalAngularDefect);
    std::printf("implicit_planar_scheme midpointCayley=%d radialDissipation=%d endpointDamping=%d\n",int(world.momentum),int(world.radialDissipation),int(world.endpointDamping));
    if((world.momentum||requireAngular)&&std::abs(totalAngularDefect)>1e-8)throw std::runtime_error("implicit planar discrete angular balance failed");
    if(!loaded&&momentumError>1e-8)throw std::runtime_error("implicit planar internal reactions violate linear momentum");
    if(gap>=.005||gain>1||stepGain>1||residual>1e-8||(loaded&&(support<=1000||penetration>=.005)))throw std::runtime_error("implicit planar original physical gate failed");
    if(discrete&&(workError>1e-6||lawError>1e-6||displacementError>1e-12))throw std::runtime_error("implicit planar independent work/displacement gate failed");
}
static void contracts() {
    double derivativeIdentity=0;
    for(double angle:{0.,1e-9,.3,-2.7,6.4}) {
        const Body before{100,10,{.2,-.3,.4}},after{100,10,{.27,-.41,.4+angle}};
        const std::array<double,2> local={.13,-.7};
        const auto a=point(before,local),b=point(after,local),j=discretePoint(before,after,local);
        derivativeIdentity=std::max({derivativeIdentity,std::abs(b.y-a.y-(after.q[0]-before.q[0])+j.rz*angle),
            std::abs(b.z-a.z-(after.q[1]-before.q[1])-j.ry*angle)});
    }
    if(derivativeIdentity>1e-12)throw std::runtime_error("implicit planar finite rotation derivative identity failed");
    auto world=configuredWorld();world.bodies={{1000,200,{}},{50,1./3,{}}};world.supportBody=1;world.captures={{0,1,{0,0},{0,0}}};
    double support=0,maxBalance=0;for(int i=0;i<60;++i){world.step(1./60);support+=world.normalImpulse;maxBalance=std::max(maxBalance,world.workBalanceError);}
    const double expectedGap=1000*9.81/world.stiffness;
    const double gapError=std::abs((world.bodies[1].q[0]-world.bodies[0].q[0])-expectedGap);
    const double finalSupport=world.normalImpulse,expectedSupport=1050*9.81/60;
    std::printf("implicit_static_probe midpointCayley=%d gapErrorM=%.12g supportErrorNs=%.12g workErrorJ=%.12g\n",int(world.momentum),gapError,std::abs(finalSupport-expectedSupport),maxBalance);
    if(gapError>1e-12||std::abs(finalSupport-expectedSupport)>1e-7||maxBalance>1e-6)throw std::runtime_error("implicit planar failed original static settling/load gate");
    // Same-owner zero-rank capture keeps finite elastic load, not just zero v.
    auto zero=configuredWorld();zero.support=false;zero.gravity=0;zero.bodies={{1000,200,{}}};zero.captures={{0,0,{.0002,0},{0,0}}};zero.step(1./60);
    if(std::abs(zero.captureImpulses[0][0]+3840)>1e-7||norm(std::vector<double>(zero.bodies[0].v.begin(),zero.bodies[0].v.end()))>1e-12)
        throw std::runtime_error("implicit planar lost zero-rank constitutive reaction");
    // Invalid owners must be rejected before touching committed q/v.
    auto reject=configuredWorld();reject.support=false;reject.gravity=0;reject.bodies={{1,1,{}}};
    const auto baseline=reject.bodies;reject.captures={{0,7,{0,0},{0,0}}};
    bool invalid=false;try{reject.step(1./60);}catch(const std::invalid_argument&){invalid=true;}
    if(!invalid||reject.bodies[0].q!=baseline[0].q||reject.bodies[0].v!=baseline[0].v)throw std::runtime_error("implicit planar invalid input mutates committed state");
    // A forced nonlinear failure (huge finite initial angular rate) is retained
    // as a transaction check, without allowing extra iterations or fallback.
    auto fail=configuredWorld();fail.bodies={{1000,200,{}},{100,10,{0,-.7,0},{0,0,1e6}},{100,10,{0,.7,0}},{200,20,{}},{50,1./3,{}}};
    fail.captures={{1,2,{0,.7},{0,-.7}},{1,3,{0,.7},{0,0}},{2,4,{0,-.7},{0,0}}};const auto saved=fail.bodies;
    bool rejected=false;try{fail.step(1./60);}catch(const std::runtime_error&){rejected=true;}
    if(!rejected)throw std::runtime_error("implicit planar nonlinear rejection fixture unexpectedly converged");
    for(size_t b=0;b<saved.size();++b)if(fail.bodies[b].q!=saved[b].q||fail.bodies[b].v!=saved[b].v)throw std::runtime_error("implicit planar rejected step leaks state");
    std::printf("implicit_contracts derivativeIdentityM=%.12g staticGapErrorM=%.12g supportImpulseErrorNs=%.12g workBalanceErrorJ=%.12g zeroRankImpulseNs=%.12g invalidRollback=%d nonlinearRollback=%d supportTotalNs=%.12g\n",
        derivativeIdentity,gapError,std::abs(finalSupport-expectedSupport),maxBalance,zero.captureImpulses[0][0],int(invalid),int(rejected),support);
}
static void conservation() {
    World world;world.momentum=true;world.support=false;world.gravity=0;world.damping=0;
    world.bodies={{100,10,{0,-.7,0},{2.8,0,4}},{150,12,{0,.7,0},{-2.8,0,4}}};
    world.captures={{0,1,{0,.7},{0,-.7}}};
    auto momentum=[&](){Vec result{};for(const auto& b:world.bodies){result[0]+=b.mass*b.v[0];result[1]+=b.mass*b.v[1];
        result[2]+=b.inertia*b.v[2]+b.mass*(b.q[0]*b.v[1]-b.q[1]*b.v[0]);}return result;};
    const auto initial=momentum();const double initialEnergy=world.energy();
    double maxEnergy=0,maxLinear=0,maxAngular=0,maxWork=0,maxDefect=0;
    for(int step=0;step<60;++step){world.step(1./60);const auto current=momentum();
        maxEnergy=std::max(maxEnergy,std::abs(world.energy()-initialEnergy));
        maxLinear=std::max(maxLinear,std::hypot(current[0]-initial[0],current[1]-initial[1]));
        maxAngular=std::max(maxAngular,std::abs(current[2]-initial[2]));maxWork=std::max(maxWork,world.workBalanceError);maxDefect+=world.angularBalanceError;
    }
    // Nonzero separation and shear damping have a real noncentral couple. The
    // audit must retain it, rather than projecting angular momentum to a constant.
    World damped;damped.momentum=true;damped.support=false;damped.gravity=0;
    damped.bodies={{100,10,{0,0,0},{0,.01,0}},{150,12,{.0001,0,0},{0,-.02,0}}};damped.captures={{0,1,{0,0},{0,0}}};
    damped.step(1./60);const double coupled=damped.endpointAngularImpulse;
    std::printf("momentum_conservation hz=60 steps=60 damping=0 energyErrorJ=%.12g linearErrorNs=%.12g angularErrorKgM2ps=%.12g workErrorJ=%.12g angularBalance=%.12g dampingCouple=%.12g dampingBalance=%.12g\n",
        maxEnergy,maxLinear,maxAngular,maxWork,maxDefect,coupled,damped.angularBalanceError);
    if(maxEnergy>1e-6||maxLinear>1e-8||maxAngular>1e-8||maxWork>1e-6||std::abs(maxDefect)>1e-8||
        std::abs(coupled)<1e-6||std::abs(damped.angularBalanceError)>1e-8)throw std::runtime_error("momentum/energy conservation or physical damping couple failed");
}
static void midpointLocal() {
    World pair;pair.momentum=true;pair.support=false;pair.gravity=0;
    pair.bodies={{1000,200,{.0001,-.0002,0},{.03,-.02,0}},{50,1./3,{},{-.01,.015,0}}};pair.captures={{0,1,{0,0},{0,0}}};
    const auto before=pair.bodies;const double dt=1./60,w=1./1000+1./50;
    const double factor=dt*w*(pair.damping/2+dt*pair.stiffness/4);
    pair.step(dt);double velocityError=0,positionError=0;
    for(int d=0;d<2;++d){const double e0=before[0].q[d]-before[1].q[d],u0=before[0].v[d]-before[1].v[d];
        const double u1=((1-factor)*u0-dt*w*pair.stiffness*e0)/(1+factor);
        const double e1=e0+dt*.5*(u0+u1);
        velocityError=std::max(velocityError,std::abs(pair.bodies[0].v[d]-pair.bodies[1].v[d]-u1));
        positionError=std::max(positionError,std::abs(pair.bodies[0].q[d]-pair.bodies[1].q[d]-e1));}
    World equilibrium;equilibrium.momentum=true;equilibrium.supportBody=1;
    const double compression=1000*9.81/equilibrium.stiffness;
    equilibrium.bodies={{1000,200,{-compression,0,0}},{50,1./3,{}}};equilibrium.captures={{0,1,{0,0},{0,0}}};
    double equilibriumSpeed=0,equilibriumGapError=0,equilibriumSupportError=0;
    for(int step=0;step<60;++step){equilibrium.step(dt);equilibriumGapError=std::max(equilibriumGapError,std::abs(equilibrium.bodies[1].q[0]-equilibrium.bodies[0].q[0]-compression));
        for(const auto& b:equilibrium.bodies)for(double v:b.v)equilibriumSpeed=std::max(equilibriumSpeed,std::abs(v));
        equilibriumSupportError=std::max(equilibriumSupportError,std::abs(equilibrium.normalImpulse-1050*9.81*dt));}
    World zero;zero.momentum=true;zero.support=false;zero.gravity=0;zero.bodies={{1000,200,{}}};zero.captures={{0,0,{.0002,0},{0,0}}};zero.step(dt);
    std::printf("momentum_local analyticVelocityError=%.12g analyticPositionErrorM=%.12g workErrorJ=%.12g equilibriumSpeed=%.12g equilibriumGapErrorM=%.12g equilibriumSupportErrorNs=%.12g zeroRankImpulseNs=%.12g\n",
        velocityError,positionError,pair.workBalanceError,equilibriumSpeed,equilibriumGapError,equilibriumSupportError,zero.captureImpulses[0][0]);
    if(velocityError>1e-8||positionError>1e-12||pair.workBalanceError>1e-6||equilibriumSpeed>1e-8||equilibriumGapError>1e-12||equilibriumSupportError>1e-7||
        std::abs(zero.captureImpulses[0][0]+3840)>1e-7)throw std::runtime_error("midpoint local constitutive/equilibrium/zero-rank response failed");
}
int main(int argc,char** argv){try{const std::string mode=argc>1?argv[1]:"loaded";if(mode=="contracts")contracts();
    else if(mode=="conservation")conservation();
    else if(mode=="midpoint-local")midpointLocal();
    else if(mode=="angular")run(false,false,true,true);
    else {if(mode!="world"&&mode!="loaded"&&mode!="supported")throw std::invalid_argument("unknown implicit planar mode");run(mode!="world",mode=="supported",argc<3||std::string(argv[2])!="endpoint");}
    return 0;}catch(const std::exception& e){std::fprintf(stderr,"%s\n",e.what());return 1;}}
