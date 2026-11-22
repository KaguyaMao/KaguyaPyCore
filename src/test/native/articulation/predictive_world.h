// Experimental exact convex closest points before integration. Positive gaps
// retain Bullet's -gap/dt normal target; no collision margins or poses change.
#pragma once
#include "BulletDynamics/Featherstone/btMultiBodyDynamicsWorld.h"
#include "BulletCollision/CollisionDispatch/btCollisionObjectWrapper.h"
#include <vector>
#include <functional>
#include <array>

class PredictiveWorld final : public btMultiBodyDynamicsWorld {
    std::vector<btPersistentManifold*> predictions;
    void releasePredictions() {
        for(auto* manifold:predictions) getDispatcher()->releaseManifold(manifold);
        predictions.clear();
    }
public:
    bool predictive=false;
    size_t predictedPoints=0;
    std::function<std::array<double,3>()> energyProbe;
    std::array<double,3> beforeSolve{},afterExternal{},afterSolve{},beforeIntegration{},afterIntegration{};
    using btMultiBodyDynamicsWorld::btMultiBodyDynamicsWorld;
    ~PredictiveWorld() override {releasePredictions();}
    void solveConstraints(btContactSolverInfo& info) override {
        if(energyProbe) beforeSolve=energyProbe();
        btMultiBodyDynamicsWorld::solveConstraints(info);
        if(energyProbe) afterSolve=energyProbe();
    }
    void solveExternalForces(btContactSolverInfo& info) override {
        btMultiBodyDynamicsWorld::solveExternalForces(info);
        if(energyProbe) afterExternal=energyProbe();
    }
    void integrateTransforms(btScalar dt) override {
        if(energyProbe) beforeIntegration=energyProbe();
        btMultiBodyDynamicsWorld::integrateTransforms(dt);
        if(energyProbe) afterIntegration=energyProbe();
    }
    void performDiscreteCollisionDetection() override {
        releasePredictions();
        btMultiBodyDynamicsWorld::performDiscreteCollisionDetection();
        if(!predictive) return;
        struct Closest final : btCollisionWorld::ContactResultCallback {
            PredictiveWorld& world;
            btPersistentManifold* manifold=nullptr;
            explicit Closest(PredictiveWorld& world):world(world) {m_closestDistanceThreshold=.08;}
            btScalar addSingleResult(btManifoldPoint& point,const btCollisionObjectWrapper* a,int,int,
                const btCollisionObjectWrapper* b,int,int) override {
                if(point.getDistance()<=0 || point.getDistance()>=m_closestDistanceThreshold) return 0;
                if(!manifold) {
                    manifold=world.getDispatcher()->getNewManifold(a->getCollisionObject(),b->getCollisionObject());
                    manifold->setContactBreakingThreshold(m_closestDistanceThreshold);
                    manifold->setContactProcessingThreshold(m_closestDistanceThreshold);
                    world.predictions.push_back(manifold);
                }
                // Copy the exact GJK witnesses. Geometry and material policy
                // come from the actual colliders, not an inflated support box.
                btManifoldPoint copy=point;
                copy.m_combinedFriction=a->getCollisionObject()->getFriction()*b->getCollisionObject()->getFriction();
                copy.m_combinedRestitution=0;
                manifold->addManifoldPoint(copy);
                ++world.predictedPoints;
                return 0;
            }
        };
        for(int i=0;i<getNumCollisionObjects();++i) {
            auto* a=getCollisionObjectArray()[i];
            if(!btMultiBodyLinkCollider::upcast(a) || !a->getCollisionShape()->isConvex()) continue;
            for(int j=0;j<getNumCollisionObjects();++j) {
                auto* b=getCollisionObjectArray()[j];
                if(a==b || btMultiBodyLinkCollider::upcast(b) || !b->getCollisionShape()->isConvex()) continue;
                const auto* pa=a->getBroadphaseHandle();const auto* pb=b->getBroadphaseHandle();
                if(!(pa->m_collisionFilterGroup & pb->m_collisionFilterMask) || !(pb->m_collisionFilterGroup & pa->m_collisionFilterMask)) continue;
                Closest result(*this);contactPairTest(a,b,result);
            }
        }
    }
};
