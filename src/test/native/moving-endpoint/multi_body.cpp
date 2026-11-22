// Experimental multi-body rows in a real soft-rigid world. Not a production solver.
#include "runtime_exports.h"
#include "jmePhysicsSpace.h"
#include "BulletDynamics/ConstraintSolver/btSequentialImpulseConstraintSolver.h"
#include "BulletCollision/CollisionDispatch/btConvexConvexAlgorithm.h"
#include "BulletCollision/CollisionShapes/btConvexHullShape.h"
#include "BulletCollision/CollisionShapes/btConvexPolyhedron.h"
#include "BulletCollision/CollisionShapes/btTriangleShape.h"
#include "BulletCollision/CollisionShapes/btCompoundShape.h"
#include "BulletCollision/CollisionDispatch/btManifoldResult.h"
#include "BulletCollision/NarrowPhaseCollision/btGjkPairDetector.h"
#include "BulletCollision/NarrowPhaseCollision/btPointCollector.h"
#include "BulletCollision/CollisionDispatch/btBoxBoxDetector.h"
#include "BulletCollision/CollisionDispatch/btCompoundCollisionAlgorithm.h"
#include "BulletCollision/CollisionShapes/btBoxShape.h"
#include "BulletCollision/NarrowPhaseCollision/btGjkEpaPenetrationDepthSolver.h"
#include "BulletCollision/NarrowPhaseCollision/btGjkEpa2.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <chrono>
#include <cstdlib>
#include <cstdio>
#include <cstring>
#include <memory>
#include <mutex>
#include <unordered_map>
#include <vector>

#if defined(__GNUC__) && defined(__ELF__) && (defined(__x86_64__) || defined(__i386__))
// GCC's x86 target clone resolver uses ELF indirect functions.
// Dispatch once per hot operation, never require AVX2 on an older CPU. These
// kernels vectorize independent components/columns, not floating-point sums.
#define ROWS_VECTOR_KERNEL __attribute__((target_clones("avx2","default")))
#define ROWS_INLINE inline __attribute__((always_inline))
#else
#define ROWS_VECTOR_KERNEL
#define ROWS_INLINE inline
#endif

namespace {
struct Term {
    btVector3 linear, angular;
    bool nonzero() const {
        return linear.x() != 0 || linear.y() != 0 || linear.z() != 0
            || angular.x() != 0 || angular.y() != 0 || angular.z() != 0;
    }
};
struct StageTimer {
    double* total;
    std::chrono::steady_clock::time_point start;
    explicit StageTimer(double* total) : total(total) {
        if (total) start = std::chrono::steady_clock::now();
    }
    ~StageTimer() {
        if (total) *total += std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
    }
};
struct Extension {
    btVector3 outer, axis, normal;
    btScalar length;
    bool clipped;
    btVector3 stationNormal{0,0,1};
    btVector3 outerNormal{0,0,1};
    bool capped = false;
    btVector3 capPoint{0,0,0},capNormal{0,0,1};
    btScalar halfWidth = .2f,halfThickness = .03f;
};
bool insideEndpointChart(const btRigidBody& body,const Extension& extension,const btVector3& plane) {
    const auto projection = (body.getWorldTransform().getBasis()*extension.axis).dot(plane);
    return std::isfinite(projection) && btFabs(projection) >= .2f;
}
struct CutIntersection {
    bool active = false;
    btVector3 outerVelocity,foldVelocity,sideVelocity,side;
};
CutIntersection cutIntersection(const btRigidBody& body,const Extension& extension,const btVector3& position) {
    CutIntersection result;
    if (!extension.clipped || extension.length == 0 || extension.outerNormal.distance2(extension.stationNormal) < 1e-12f) return result;
    const auto& basis = body.getWorldTransform().getBasis();
    const auto direction = basis*extension.axis,up = basis*extension.normal,axle = up.cross(direction);
    const auto relative = position-body.getWorldTransform().getOrigin()-basis*extension.outer;
    const auto transverse = up*relative.dot(up)+axle*relative.dot(axle);
    const auto outerShear = transverse.dot(extension.outerNormal)/direction.dot(extension.outerNormal);
    const auto foldShear = transverse.dot(extension.stationNormal)/direction.dot(extension.stationNormal);
    // Only the collapsed-width boundary uses this map. Interior points retain
    // their ordinary material fraction; margin points may be just outside it.
    if (btFabs(extension.length+outerShear-foldShear) > 3e-4f) return result;
    const auto xDistance = btFabs(btFabs(relative.dot(axle))-extension.halfWidth),
        yDistance = btFabs(btFabs(relative.dot(up))-extension.halfThickness);
    result.side = yDistance <= xDistance ? up : axle;
    const auto& a = extension.outerNormal; const auto& b = extension.stationNormal; const auto& c = result.side;
    const auto determinant = a.dot(b.cross(c));
    if (btFabs(determinant) < 1e-6f) return result;
    result.outerVelocity = b.cross(c)/determinant;
    result.foldVelocity = c.cross(a)/determinant;
    result.sideVelocity = a.cross(b)/determinant;
    result.active = true;
    return result;
}
btScalar materialFraction(const btVector3& relative,const btVector3& direction,const btVector3& up,
    const btVector3& axle,const Extension& extension) {
    const auto height = relative.dot(up),width = relative.dot(axle);
    if (!extension.clipped) return btClamped(relative.dot(direction)/extension.length,btScalar(0),btScalar(1));
    if (extension.outerNormal.distance2(extension.stationNormal) <= 1e-12) {
        const auto shear = (height*up.dot(extension.stationNormal)+width*axle.dot(extension.stationNormal))/direction.dot(extension.stationNormal);
        return btClamped((relative.dot(direction)+shear)/extension.length,btScalar(0),btScalar(1));
    }
    const auto outerShear = extension.clipped
        ? (height*up.dot(extension.outerNormal)+width*axle.dot(extension.outerNormal))/direction.dot(extension.outerNormal) : btScalar(0);
    const auto foldShear = extension.clipped
        ? (height*up.dot(extension.stationNormal)+width*axle.dot(extension.stationNormal))/direction.dot(extension.stationNormal) : btScalar(0);
    const auto length = extension.length+outerShear-foldShear;
    return btClamped((relative.dot(direction)+outerShear)/length,btScalar(0),btScalar(1));
}
btScalar stationSensitivity(const btRigidBody& body,const Extension& extension,const btVector3& position,const btVector3& normal) {
    if (extension.length == 0) return 0;
    const auto seam = cutIntersection(body,extension,position);
    if (seam.active) return seam.foldVelocity.dot(normal);
    const auto& basis = body.getWorldTransform().getBasis();
    const auto direction = basis*extension.axis, up = basis*extension.normal, axle = up.cross(direction);
    const auto relative = position-body.getWorldTransform().getOrigin()-basis*extension.outer;
    const auto denominator = direction.dot(extension.stationNormal);
    const auto fraction = materialFraction(relative,direction,up,axle,extension);
    return fraction*direction.dot(normal)/denominator;
}
Term extensionTerm(const btRigidBody& body,const Extension& extension,const btVector3& position,const btVector3& normal) {
    const auto lever = position-body.getWorldTransform().getOrigin();
    Term term{normal,lever.cross(normal)};
    if (extension.length == 0) return term;
    const auto& basis = body.getWorldTransform().getBasis();
    const auto direction = basis*extension.axis;
    const auto up = basis*extension.normal;
    const auto axle = up.cross(direction);
    const auto outer = basis*extension.outer;
    const auto seam = cutIntersection(body,extension,position);
    if (seam.active) {
        const auto q = extension.outerNormal*seam.outerVelocity.dot(normal);
        const auto side = seam.side*seam.sideVelocity.dot(normal);
        return {q+side,outer.cross(q)+lever.cross(side)};
    }
    const auto fold = outer+direction*extension.length;
    const auto height = (lever-outer).dot(up);
    const auto width = (lever-outer).dot(axle);
    const auto denominator = direction.dot(extension.stationNormal);
    const auto shear = extension.clipped ? up.dot(extension.stationNormal)/denominator : btScalar(0);
    const auto widthShear = extension.clipped ? axle.dot(extension.stationNormal)/denominator : btScalar(0);
    // Recover material fraction before the station-plane shear, rather than
    // treating the hull's sheared local Z as its extension coordinate.
    const auto fraction = materialFraction(lever-outer,direction,up,axle,extension);
    const auto factor = direction.dot(normal)/denominator;
    const auto& stationNormal = extension.stationNormal;
    term.linear -= stationNormal*(fraction*factor);
    auto rateLever = fold*fraction;
    if (extension.clipped && extension.outerNormal.distance2(stationNormal) > 1e-12) {
        const auto transverse = up*height+axle*width;
        const auto foldTransverse = transverse-direction*(height*shear+width*widthShear);
        const auto outerDenominator = direction.dot(extension.outerNormal);
        const auto outerTransverse = transverse-direction*(transverse.dot(extension.outerNormal)/outerDenominator);
        term.angular -= rateLever.cross(stationNormal)*factor;
        term.angular -= foldTransverse.cross(stationNormal)*(fraction*factor);
        term.angular -= outerTransverse.cross(extension.outerNormal)*((1-fraction)*direction.dot(normal)/outerDenominator);
        return term;
    }
    if (extension.clipped) rateLever += (up-direction*shear)*height+(axle-direction*widthShear)*width;
    term.angular -= rateLever.cross(stationNormal)*factor;
    return term;
}
// Rotation of a separate source frame's outer cut normal, through this body's
// captured outer point. Its translation is already in the capture rows; only
// the cut orientation adds contact torque to the source frame here.
btVector3 outerPlaneTorque(const btRigidBody& body,const Extension& extension,const btVector3& position,const btVector3& normal) {
    if (!extension.clipped || extension.length == 0) return {0,0,0};
    const auto& basis = body.getWorldTransform().getBasis();
    const auto direction = basis*extension.axis,up = basis*extension.normal,axle = up.cross(direction);
    const auto relative = position-body.getWorldTransform().getOrigin()-basis*extension.outer;
    const auto seam = cutIntersection(body,extension,position);
    if (seam.active) return relative.cross(extension.outerNormal)*seam.outerVelocity.dot(normal);
    const auto fraction = materialFraction(relative,direction,up,axle,extension);
    const auto transverse = up*relative.dot(up)+axle*relative.dot(axle);
    const auto denominator = direction.dot(extension.outerNormal);
    const auto cut = transverse-direction*(transverse.dot(extension.outerNormal)/denominator);
    return cut.cross(extension.outerNormal)*((1-fraction)*direction.dot(normal)/denominator);
}
btVector3 foldPlaneTorque(const btRigidBody& body,const Extension& extension,const btVector3& position,
    const btVector3& normal,const btVector3& sourcePoint) {
    if (extension.length == 0) return {0,0,0};
    const auto seam = cutIntersection(body,extension,position);
    if (seam.active) return (position-sourcePoint).cross(extension.stationNormal)*seam.foldVelocity.dot(normal);
    const auto& basis = body.getWorldTransform().getBasis();
    const auto direction = basis*extension.axis,up = basis*extension.normal,axle = up.cross(direction);
    const auto outer = body.getWorldTransform().getOrigin()+basis*extension.outer;
    const auto relative = position-outer;
    const auto fraction = materialFraction(relative,direction,up,axle,extension);
    const auto denominator = direction.dot(extension.stationNormal);
    auto end = outer+direction*extension.length;
    if (extension.clipped) {
        auto transverse = up*relative.dot(up)+axle*relative.dot(axle);
        end += transverse-direction*(transverse.dot(extension.stationNormal)/denominator);
    }
    return (end-sourcePoint).cross(extension.stationNormal)*(fraction*direction.dot(normal)/denominator);
}
struct SurfaceMap {
    Term body;
    btScalar foldSensitivity = 0,capSensitivity = 0;
    btVector3 outerTorque{0,0,0},foldTorque{0,0,0},capTorque{0,0,0};
};
SurfaceMap surfaceMap(const btRigidBody& body,const Extension& extension,const btVector3& position,
    const btVector3& normal,const btVector3& foldPoint) {
    SurfaceMap map;
    auto effective = extension;
    if (extension.capped && extension.length != 0) {
        const auto& basis = body.getWorldTransform().getBasis();
        const auto direction = basis*extension.axis,up = basis*extension.normal,axle = up.cross(direction);
        const auto outer = body.getWorldTransform().getOrigin()+basis*extension.outer;
        const auto relative = position-outer,transverse = up*relative.dot(up)+axle*relative.dot(axle);
        const auto foldEnd = extension.length-transverse.dot(extension.stationNormal)/direction.dot(extension.stationNormal);
        const auto capLength = (extension.capPoint-outer).dot(extension.capNormal)/direction.dot(extension.capNormal);
        const auto capEnd = capLength-transverse.dot(extension.capNormal)/direction.dot(extension.capNormal);
        if (btFabs(foldEnd-capEnd) < 3e-4f && btFabs(relative.dot(direction)-foldEnd) < 3e-4f) {
            // A vertex on the fold/opposite-cap intersection moves with both
            // actual endpoint planes and its width/thickness side. Interior
            // contacts use the material fraction of the active terminal face.
            const auto side = btFabs(btFabs(relative.dot(up))-extension.halfThickness)
                <= btFabs(btFabs(relative.dot(axle))-extension.halfWidth) ? up : axle;
            const auto determinant = extension.stationNormal.dot(extension.capNormal.cross(side));
            if (btFabs(determinant) > 1e-6f) {
                map.foldSensitivity = extension.capNormal.cross(side).dot(normal)/determinant;
                map.capSensitivity = side.cross(extension.stationNormal).dot(normal)/determinant;
                const auto term = side*(extension.stationNormal.cross(extension.capNormal).dot(normal)/determinant);
                map.body = {term,(position-body.getWorldTransform().getOrigin()).cross(term)};
                map.foldTorque = (position-foldPoint).cross(extension.stationNormal)*map.foldSensitivity;
                map.capTorque = (position-extension.capPoint).cross(extension.capNormal)*map.capSensitivity;
                return map;
            }
        }
        if ((extension.length > 0 ? 1 : -1)*(capEnd-foldEnd) < 0) {
            effective.length = capLength; effective.stationNormal = extension.capNormal;
            map.body = extensionTerm(body,effective,position,normal);
            map.outerTorque = outerPlaneTorque(body,effective,position,normal);
            map.capSensitivity = stationSensitivity(body,effective,position,normal);
            map.capTorque = foldPlaneTorque(body,effective,position,normal,extension.capPoint);
            return map;
        }
    }
    map.body = extensionTerm(body,effective,position,normal);
    map.foldSensitivity = stationSensitivity(body,effective,position,normal);
    map.outerTorque = outerPlaneTorque(body,effective,position,normal);
    map.foldTorque = foldPlaneTorque(body,effective,position,normal,foldPoint);
    return map;
}
struct IntervalCap {
    int source = -1,frame = -1;
    btVector3 pivot{0,0,0},normal{0,0,1};
};
struct SharedCut {
    int previous = -1,next = -1;
    btVector3 previousAxis{0,0,1},nextAxis{0,0,1};
};
struct Row {
    std::vector<Term> terms;
    std::vector<size_t> activeTerms;
    std::vector<std::array<double,3>> inverseSpin;
    btScalar target, lower, upper, diagonal = 0, compliance = 0;
    // Many projected reactions can nearly cancel a loaded row's impulse.
    // Preserve their scalar sum independently of Bullet's float velocities.
    double impulse = 0;
};
struct ProjectedContact {
    Row row;
    int nativeIndex;
    std::vector<btScalar> reaction;
    btScalar diagonal;
    std::vector<std::array<double,6>> wrenches;
    std::vector<size_t> activeBodies;
};
struct FaceContact {
    btPersistentManifold* manifold;
    btManifoldPoint point;
};

// Standard btTypedConstraint only joins two bodies. Zero-row links put every
// participant into one island; they add no fictitious physical constraint.
class IslandLink final : public btPoint2PointConstraint {
public:
    IslandLink(btRigidBody& a, btRigidBody& b) : btPoint2PointConstraint(a, b, {0,0,0}, {0,0,0}) {}
    void getInfo1(btConstraintInfo1* info) override { info->m_numConstraintRows = 0; info->nub = 0; }
    void getInfo2(btConstraintInfo2*) override {}
};

class RowSolver final : public btSequentialImpulseConstraintSolver {
public:
    std::vector<btRigidBody*> participants;
    std::vector<Row> rows;
    std::vector<size_t> boundedRows;
    bool boundedProjection = false;
    std::vector<bool> projectedBounds;
    std::vector<std::vector<btScalar>> boundedReactions;
    std::vector<double> boundedDiagonals;
    std::vector<int> indices;
    // Keep each body's original ascending row order while avoiding thousands
    // of exactly-zero products in a full running-gear island.
    std::vector<std::vector<size_t>> participantRows;
    struct ParticipantTerm { size_t row; std::array<double,6> values; };
    std::vector<std::vector<ParticipantTerm>> participantTerms;
    std::vector<std::vector<double>> gram;
    // The Jacobians/inverse masses do not change inside one native solve.
    // Cache the same elimination, including pivot order and every multiplier;
    // each RHS still follows exactly the original arithmetic sequence.
    std::vector<std::vector<double>> gramFactors,gramElimination,sparseWorkspace;
    std::vector<double> sparsePivotValues;
    mutable std::vector<double> blockRhs;
    std::vector<btScalar> blockDeltas,projectedReactions;
    std::vector<double> contactRhs,contactDeltas;
    struct SavedContact { btScalar diagonal,rhs,penetration,cfm,impulse; };
    std::vector<SavedContact> savedNormals,savedFriction;
    std::vector<double> gramScales;
    std::vector<size_t> gramPermutation,gramPivots;
    std::vector<std::vector<std::pair<size_t,double>>> forwardTerms,backwardTerms;
    size_t gramRank = 0;
    bool sparseFactor = false;
    std::vector<double> sparseDiagonal;
    std::vector<size_t> sparseOrder;
    std::vector<size_t> cachedSparseOrder;
    std::vector<std::vector<std::pair<size_t,double>>> sparseColumns;
    std::vector<std::vector<std::pair<size_t,size_t>>> sparseRuns;
    size_t sparseSuccesses = 0,sparseFailures = 0,sparseFailureRank = 0;
    double sparseFailurePivot = 0;
    std::vector<ProjectedContact> contacts;
    std::vector<ProjectedContact> contactCandidates;
    std::vector<bool> projectedNormals;
    struct FrictionPair {
        int normal, first;
        std::array<Row,2> rows;
        std::array<std::vector<btScalar>,2> reactions;
        std::array<double,3> mass; // symmetric constrained inverse mass: xx, xy, yy
        std::vector<std::array<double,12>> wrenches;
        std::vector<size_t> activeBodies;
        bool projected = false;
    };
    bool coupledFriction = false;
    bool constrainedRecovery = false; // experimental only; rejected downstream rollout
    std::vector<FrictionPair> frictionPairs;
    std::vector<bool> pairedFriction;
    std::vector<Extension> extensions;
    std::vector<int> stationSources;
    std::vector<int> outerFrameSources;
    std::vector<btVector3> outerFrameNormals;
    std::vector<int> stationFrameSources;
    std::vector<btVector3> stationFrameNormals,stationFramePivots;
    std::vector<IntervalCap> intervalCaps;
    std::vector<SharedCut> sharedCuts;
    std::vector<btVector3> stationNormals;
    std::vector<btVector3> outerNormals;
    std::vector<btVector3> stationPivots;
    std::vector<btVector3> sectionHalfExtents;
    // Sub-float remainder of each impulse update. Keep the original row order:
    // a loaded mechanism can apply many large cancelling reactions even when
    // its final velocity is small. This is numerical integration of each real
    // impulse, never a post-solve velocity projection or reconstructed state.
    std::vector<std::array<double,6>> velocityRemainders;
    struct BodyResponse {
        double inverseMass;
        std::array<std::array<double,4>,3> inertiaColumns;
    };
    std::vector<BodyResponse> bodyResponses;
    std::vector<Row> movingNormals,movingFriction;
    bool equalityBlock = false;
    bool contactProjection = false;
    bool active = false, invalidIsland = false;
    jlong blockSolves = 0, blockFallbacks = 0, projectedSolves = 0;
    mutable jlong incompatibleBlocks = 0, boundedBlocks = 0;
    mutable btScalar worstIncompatibility = 0, worstBoundExcess = 0;
    mutable int incompatibleRow = -1, boundedRow = -1;
    std::vector<jfloat> lastContactImpulses;
    std::vector<jdouble> lastContactImpulsesDp;
    std::vector<jfloat> lastSolveWork;
    std::vector<jfloat> lastPhysicalWork;
    std::vector<jfloat> lastContactGeometry;
    std::vector<jfloat> lastContactRows;
    std::vector<jdouble> lastContactSolveState;
    std::vector<jdouble> lastMomentumAudit;
    std::array<jdouble,5> lastPreciseWork{};
    std::vector<jfloat> pendingFaceCandidates,lastFaceCandidates;
    std::vector<jfloat> pendingGjkCandidates,lastGjkCandidates;
    std::vector<FaceContact> pendingFaceContacts;
    int mappedNormals = 0, mappedFriction = 0;
    const bool profile = std::getenv("SPARK_ENDPOINT_PROFILE") != nullptr;
    double setupSeconds = 0,contactSeconds = 0,iterationSeconds = 0,finishSeconds = 0;
    double gramSeconds = 0,factorSeconds = 0,projectionSeconds = 0;
    double movingSeconds = 0,blockSeconds = 0,projectedSeconds = 0;
    double frictionSetupSeconds = 0,frictionSolveSeconds = 0;
    size_t profileSteps = 0;

    template<class Add> bool sharedCutReaction(size_t body,int cut,const btVector3& normal,const btVector3& torque,Add&& add) const {
        if (sharedCuts.empty() || sharedCuts[body*3+cut].previous < 0) return false;
        const auto& source = sharedCuts[body*3+cut];
        const auto a = participants[source.previous]->getWorldTransform().getBasis()*source.previousAxis;
        const auto b = participants[source.next]->getWorldTransform().getBasis()*source.nextAxis;
        const auto covector = torque.cross(normal)/(a+b).length();
        const auto projected = covector-normal*covector.dot(normal);
        add(source.previous,btVector3(0,0,0),a.cross(projected));
        add(source.next,btVector3(0,0,0),b.cross(projected));
        return true;
    }
    /** One transpose map for surface velocity and contact-impulse reactions. */
    template<class Add> Term mapSurface(size_t index,const btVector3& position,const btVector3& covector,Add&& add,bool& coupled) const {
        const auto& body = *participants[index];
        const auto& extension = extensions[index];
        const int stationFrame = stationFrameSources.empty() ? -1 : stationFrameSources[index];
        const int source = stationSources.empty() ? -1 : stationSources[index];
        const auto foldPoint = source >= 0 ? participants[source]->getWorldTransform()*stationPivots[index] :
            stationFrame >= 0 ? participants[stationFrame]->getWorldTransform()*stationFramePivots[index] :
            stationFramePivots.empty() ? btVector3(0,0,0) : stationFramePivots[index];
        const auto map = surfaceMap(body,extension,position,covector,foldPoint);
        if (source >= 0) {
            const auto linear = extension.stationNormal*map.foldSensitivity;
            const auto lever = participants[source]->getWorldTransform().getBasis()*stationPivots[index];
            add(source,linear,lever.cross(linear));
            coupled = true;
        }
        const int frame = outerFrameSources.empty() ? -1 : outerFrameSources[index];
        if (sharedCutReaction(index,0,extension.outerNormal,map.outerTorque,add)) coupled = true;
        else if (frame >= 0) { add(frame,btVector3(0,0,0),map.outerTorque); coupled = true; }
        if (sharedCutReaction(index,1,extension.stationNormal,map.foldTorque,add)) coupled = true;
        else if (stationFrame >= 0) { add(stationFrame,btVector3(0,0,0),map.foldTorque); coupled = true; }
        if (extension.capped) {
            const auto& cap = intervalCaps[index];
            const auto linear = extension.capNormal*map.capSensitivity;
            add(cap.source,linear,(extension.capPoint-participants[cap.source]->getWorldTransform().getOrigin()).cross(linear));
            if (!sharedCutReaction(index,2,extension.capNormal,map.capTorque,add) && cap.frame >= 0)
                add(cap.frame,btVector3(0,0,0),map.capTorque);
            coupled = true;
        }
        return map.body;
    }

    void refreshSurfaceFrames() {
        for (size_t i = 0; i < outerFrameSources.size() && i < extensions.size(); ++i)
            if (outerFrameSources[i] >= 0) extensions[i].outerNormal =
                participants[outerFrameSources[i]]->getWorldTransform().getBasis()*outerFrameNormals[i];
        for (size_t i = 0; i < stationFrameSources.size() && i < extensions.size(); ++i)
            if (stationFrameSources[i] >= 0) extensions[i].stationNormal =
                participants[stationFrameSources[i]]->getWorldTransform().getBasis()*stationFrameNormals[i];
        for (size_t i = 0; i < intervalCaps.size() && i < extensions.size(); ++i) {
            const auto& cap = intervalCaps[i]; auto& extension = extensions[i];
            extension.capped = cap.source >= 0;
            if (!extension.capped) continue;
            extension.capPoint = participants[cap.source]->getWorldTransform()*cap.pivot;
            extension.capNormal = cap.frame < 0 ? cap.normal : participants[cap.frame]->getWorldTransform().getBasis()*cap.normal;
        }
        for (size_t i = 0; i < sharedCuts.size(); ++i) if (sharedCuts[i].previous >= 0 && i/3 < extensions.size()) {
            const auto& source = sharedCuts[i];
            const auto a = participants[source.previous]->getWorldTransform().getBasis()*source.previousAxis;
            const auto b = participants[source.next]->getWorldTransform().getBasis()*source.nextAxis;
            const auto normal = (a+b).normalized();
            if (i%3 == 0) extensions[i/3].outerNormal = normal;
            else if (i%3 == 1) extensions[i/3].stationNormal = normal;
            else extensions[i/3].capNormal = normal;
        }
    }

    bool surfaceVelocity(size_t index,const btVector3& point,btVector3& result) {
        const auto& body = *participants[index];
        if (index >= extensions.size() || extensions[index].length == 0) {
            result = body.getVelocityInLocalPoint(point-body.getWorldTransform().getOrigin());
            return std::isfinite(result.length2());
        }
        // Contact callbacks query one committed surface. Updating every world's
        // surface per contact would make this O(participants * contact points).
        auto& extension = extensions[index];
        if (!outerFrameSources.empty() && outerFrameSources[index] >= 0)
            extension.outerNormal = participants[outerFrameSources[index]]->getWorldTransform().getBasis()*outerFrameNormals[index];
        if (!stationFrameSources.empty() && stationFrameSources[index] >= 0)
            extension.stationNormal = participants[stationFrameSources[index]]->getWorldTransform().getBasis()*stationFrameNormals[index];
        if (!intervalCaps.empty()) {
            const auto& cap = intervalCaps[index]; extension.capped = cap.source >= 0;
            if (extension.capped) {
                extension.capPoint = participants[cap.source]->getWorldTransform()*cap.pivot;
                extension.capNormal = cap.frame < 0 ? cap.normal : participants[cap.frame]->getWorldTransform().getBasis()*cap.normal;
            }
        }
        if (!sharedCuts.empty()) for (int cut = 0; cut < 3; ++cut) {
            const auto& source = sharedCuts[index*3+cut];
            if (source.previous < 0) continue;
            const auto sum = participants[source.previous]->getWorldTransform().getBasis()*source.previousAxis
                +participants[source.next]->getWorldTransform().getBasis()*source.nextAxis;
            if (!std::isfinite(sum.length2()) || sum.length2() < 1e-8f) return false;
            const auto normal = sum.normalized();
            if (cut == 0) extension.outerNormal = normal;
            else if (cut == 1) extension.stationNormal = normal;
            else extension.capNormal = normal;
        }
        if (!insideEndpointChart(body,extension,extension.outerNormal)
            || !insideEndpointChart(body,extension,extension.stationNormal)
            || (extension.capped && !insideEndpointChart(body,extension,extension.capNormal))) return false;
        result.setZero();
        for (int axis = 0; axis < 3; ++axis) {
            btVector3 covector(0,0,0); covector[axis] = 1;
            bool coupled = false;
            const auto add = [&](size_t i,const btVector3& linear,const btVector3& angular) {
                result[axis] += linear.dot(participants[i]->getLinearVelocity())
                    +angular.dot(participants[i]->getAngularVelocity());
            };
            const auto term = mapSurface(index,point,covector,add,coupled);
            add(index,term.linear,term.angular);
        }
        return std::isfinite(result.length2());
    }

    double speed(const Row& row) const {
        double result = 0;
        for (size_t i : row.activeTerms) {
            const auto& body = m_tmpSolverBodyPool[indices[i]];
            const auto& term = row.terms[i];
            for (int axis = 0; axis < 3; ++axis) {
                result += double(term.linear[axis])*(double(body.m_linearVelocity[axis])+body.m_externalForceImpulse[axis]+body.m_deltaLinearVelocity[axis])
                    +double(term.angular[axis])*(double(body.m_angularVelocity[axis])+body.m_externalTorqueImpulse[axis]+body.m_deltaAngularVelocity[axis]);
            }
        }
        return result;
    }

    // Inline into the dispatched caller; dispatching per participant would
    // outweigh the arithmetic saved by these independent SIMD lanes.
    ROWS_INLINE void addWrench(size_t i,const double* wrench) {
        auto& body = *participants[i]; auto& solverBody = m_tmpSolverBodyPool[indices[i]];
#if defined(__GNUC__) && (defined(__x86_64__) || defined(__i386__))
        using Four = double __attribute__((vector_size(32)));
        Four spin{};
        for (int component = 0; component < 3; ++component) {
            Four column; std::memcpy(&column,bodyResponses[i].inertiaColumns[component].data(),sizeof(column));
            const auto impulse = wrench[component+3];
            spin += column * Four{impulse,impulse,impulse,impulse};
        }
        const auto mass = bodyResponses[i].inverseMass;
        Four v{double(solverBody.m_deltaLinearVelocity[0]),double(solverBody.m_deltaLinearVelocity[1]),double(solverBody.m_deltaLinearVelocity[2]),0};
        Four w{double(solverBody.m_deltaAngularVelocity[0]),double(solverBody.m_deltaAngularVelocity[1]),double(solverBody.m_deltaAngularVelocity[2]),0};
        v += Four{velocityRemainders[i][0],velocityRemainders[i][1],velocityRemainders[i][2],0};
        w += Four{velocityRemainders[i][3],velocityRemainders[i][4],velocityRemainders[i][5],0};
        v += Four{wrench[0],wrench[1],wrench[2],0} * Four{mass,mass,mass,mass};
        w += spin;
        for (int axis = 0; axis < 3; ++axis) {
            solverBody.m_deltaLinearVelocity[axis] = btScalar(v[axis]);
            solverBody.m_deltaAngularVelocity[axis] = btScalar(w[axis]);
            velocityRemainders[i][axis] = v[axis]-double(solverBody.m_deltaLinearVelocity[axis]);
            velocityRemainders[i][axis+3] = w[axis]-double(solverBody.m_deltaAngularVelocity[axis]);
        }
#else
        for (int axis = 0; axis < 3; ++axis) {
            double angular = 0;
            for (int component = 0; component < 3; ++component)
                angular += double(body.getInvInertiaTensorWorld()[axis][component])*wrench[component+3];
            const double linear = double(solverBody.m_deltaLinearVelocity[axis])+velocityRemainders[i][axis]
                +wrench[axis]*body.getInvMass();
            const double spin = double(solverBody.m_deltaAngularVelocity[axis])+velocityRemainders[i][axis+3]+angular;
            solverBody.m_deltaLinearVelocity[axis] = btScalar(linear);
            solverBody.m_deltaAngularVelocity[axis] = btScalar(spin);
            velocityRemainders[i][axis] = linear-double(solverBody.m_deltaLinearVelocity[axis]);
            velocityRemainders[i][axis+3] = spin-double(solverBody.m_deltaAngularVelocity[axis]);
        }
#endif
    }

    void apply(const Row& row, double delta) {
        for (size_t i : row.activeTerms) {
            const auto& t = row.terms[i]; double wrench[6];
            for (int axis = 0; axis < 3; ++axis) {
                wrench[axis] = double(t.linear[axis])*delta;
                wrench[axis+3] = double(t.angular[axis])*delta;
            }
            addWrench(i,wrench);
        }
    }

    ROWS_VECTOR_KERNEL void applyBlock(const std::vector<btScalar>& deltas,const Row* contact = nullptr,btScalar contactDelta = 0) {
        // The equality block produces simultaneous impulses. Sum their actual
        // wrenches before updating float velocities, rather than repeatedly
        // adding large cancelling reactions to the same solver body.
        for (size_t i = 0; i < indices.size(); ++i) {
            double wrench[6]{};
            if (contact) for (int axis = 0; axis < 3; ++axis) {
                    wrench[axis] = double(contact->terms[i].linear[axis])*contactDelta;
                    wrench[axis+3] = double(contact->terms[i].angular[axis])*contactDelta;
            }
            // Six independent accumulators retain each component's ascending
            // row order and exact products while allowing ordinary SSE2 packs.
#if defined(__GNUC__) && (defined(__x86_64__) || defined(__i386__))
            using Four = double __attribute__((vector_size(32)));
            using Two = double __attribute__((vector_size(16)));
            Four first; Two last;
            std::memcpy(&first,wrench,sizeof(first)); std::memcpy(&last,wrench+4,sizeof(last));
            for (const auto& term : participantTerms[i]) {
                const double delta = deltas[term.row]; Four a; Two b;
                std::memcpy(&a,term.values.data(),sizeof(a)); std::memcpy(&b,term.values.data()+4,sizeof(b));
                first += a * Four{delta,delta,delta,delta}; last += b * Two{delta,delta};
            }
            std::memcpy(wrench,&first,sizeof(first)); std::memcpy(wrench+4,&last,sizeof(last));
#else
            for (const auto& term : participantTerms[i]) {
                const double delta = deltas[term.row];
                for (int component = 0; component < 6; ++component)
                    wrench[component] += term.values[component]*delta;
            }
#endif
            addWrench(i,wrench);
        }
    }

    // Solve J M^-1 J^T d = target - Jv. Symmetric diagonal pivoting leaves dependent
    // rows at zero delta; an inconsistent residual rejects the block instead
    // of silently dropping a mechanical constraint. Small test systems only.
    ROWS_VECTOR_KERNEL void factorGram() {
        StageTimer timer(profile ? &factorSeconds : nullptr);
        const size_t count = rows.size();
        gramFactors = gram;
        if (boundedProjection) for (size_t r : boundedRows) if (projectedBounds[r]) {
            // Factor only the free equality system. Bounded coordinates keep
            // their original row indices for audits but are solved below in
            // its constrained inverse mass, never as fictitious equalities.
            for (size_t c = 0; c < count; ++c) gramFactors[r][c] = gramFactors[c][r] = 0;
            gramFactors[r][r] = 1;
        }
        gramScales.assign(count,1); gramPermutation.resize(count); gramPivots.clear();
        // A shared island mixes translational, angular and compliant rows.
        // Symmetric diagonal equilibration keeps their numerical rank from
        // depending on kilograms or lever-arm units. Check compatibility in
        // each original row's velocity units below, retaining its old bound.
        for (size_t r = 0; r < count; ++r)
            if (gramFactors[r][r] > 0) gramScales[r] = 1/std::sqrt(gramFactors[r][r]);
        for (size_t r = 0; r < count; ++r) {
            for (size_t c = 0; c < count; ++c)
                gramFactors[r][c] *= gramScales[r]*gramScales[c];
        }
        // Full-rank SPD mechanisms admit a sparse LDL solve. Eliminate the
        // least-connected remaining row, retaining every nonzero fill term.
        // A small/nonpositive pivot falls back to the original rank-revealing
        // path; dependent or incompatible rows are never silently discarded.
        sparseFactor = false;
        if (count >= 64) {
            sparseWorkspace = gramFactors;
            auto& matrix = sparseWorkspace;
            sparsePivotValues.resize(count);
            std::vector<bool> active(count,true);
            const bool reuseOrder = cachedSparseOrder.size() == count;
            std::vector<std::vector<bool>> connected;
            std::vector<size_t> degrees;
            if (!reuseOrder) { connected.assign(count,std::vector<bool>(count,false)); degrees.assign(count,0); }
            if (!reuseOrder) for (size_t r = 0; r < count; ++r) for (size_t c = 0; c < count; ++c)
                if (r != c && matrix[r][c] != 0) { connected[r][c] = true; ++degrees[r]; }
            sparseOrder.clear(); sparseColumns.resize(count); sparseRuns.resize(count); sparseDiagonal.assign(count,0);
            for (auto& column : sparseColumns) column.clear();
            bool valid = true;
            for (size_t rank = 0; rank < count; ++rank) {
                size_t pivot = reuseOrder ? cachedSparseOrder[rank] : count,degree = count;
                if (!reuseOrder) for (size_t r = 0; r < count; ++r) if (active[r]) {
                    if (degrees[r] < degree) { pivot = r; degree = degrees[r]; }
                }
                if (pivot == count || !std::isfinite(matrix[pivot][pivot]) || matrix[pivot][pivot] <= 1e-7) {
                    valid = false; ++sparseFailures; sparseFailureRank = rank;
                    sparseFailurePivot = pivot == count ? 0 : matrix[pivot][pivot]; break;
                }
                const auto diagonal = matrix[pivot][pivot];
                sparseDiagonal[pivot] = diagonal; sparseOrder.push_back(pivot); active[pivot] = false;
                auto& column = sparseColumns[pivot];
                for (size_t r = 0; r < count; ++r) if (active[r]) {
                    // Only the original-index upper triangle is updated. Read
                    // this pivot once so rank-one updates need no transposed
                    // stores and retain their exact previous arithmetic.
                    const auto value = r < pivot ? matrix[r][pivot] : matrix[pivot][r];
                    sparsePivotValues[r] = value;
                    if (value == 0) continue;
                    if (!reuseOrder) --degrees[r];
                    column.push_back({r,value/diagonal});
                }
                auto& runs = sparseRuns[pivot]; runs.clear();
                for (size_t b = 0; b < column.size();) {
                    const auto start = column[b++].first; auto end = start + 1;
                    while (b < column.size() && column[b].first == end) { ++end; ++b; }
                    runs.push_back({start,end});
                }
                for (size_t a = 0; a < column.size(); ++a) {
                    const auto i = column[a].first;
                    auto* destination = matrix[i].data(); const auto* source = sparsePivotValues.data();
                    const auto multiplier = column[a].second;
                    for (const auto& run : runs) {
                        const auto start = std::max(i,run.first),end = run.second;
                        if (start >= end) continue;
                        if (!reuseOrder) for (size_t j = start; j < end; ++j) if (i != j && !connected[i][j]) {
                            connected[i][j] = connected[j][i] = true; ++degrees[i]; ++degrees[j];
                        }
                        for (size_t j = start; j < end; ++j) destination[j] -= multiplier*source[j];
                    }
                }
            }
            if (valid) { ++sparseSuccesses; cachedSparseOrder = sparseOrder; sparseFactor = true; gramRank = count; return; }
            cachedSparseOrder.clear();
        }
        double scale = 0;
        gramElimination.resize(count);
        for (auto& row : gramElimination) { row.resize(count); std::fill(row.begin(),row.end(),0); }
        for (size_t r = 0; r < count; ++r) {
            gramPermutation[r] = r;
            scale = std::max(scale, std::abs(gramFactors[r][r]));
        }
        gramRank = 0;
        forwardTerms.assign(count,{}); backwardTerms.assign(count,{});
        for (; gramRank < count; ++gramRank) {
            const auto rank = gramRank;
            size_t pivot = rank;
            for (size_t i = rank + 1; i < count; ++i)
                if (std::abs(gramFactors[i][i]) > std::abs(gramFactors[pivot][pivot])) pivot = i;
            if (std::abs(gramFactors[pivot][pivot]) <= scale * 1e-7) break;
            gramPivots.push_back(pivot);
            std::swap(gramFactors[pivot],gramFactors[rank]);
            for (auto& row : gramFactors) std::swap(row[pivot],row[rank]);
            std::swap(gramPermutation[pivot],gramPermutation[rank]);
            // Consecutive nonzero columns retain the exact sparse update set
            // and order, while exposing unit-stride independent entries to SIMD.
            std::vector<std::pair<size_t,size_t>> columnRuns;
            for (size_t j = rank + 1; j < count;) {
                if (gramFactors[rank][j] == 0) { ++j; continue; }
                const auto start = j++;
                while (j < count && gramFactors[rank][j] != 0) ++j;
                columnRuns.push_back({start,j});
            }
            for (size_t i = rank + 1; i < count; ++i) {
                const auto factor = gramFactors[i][rank] / gramFactors[rank][rank];
                gramElimination[rank][i] = factor;
                if (factor != 0) {
                    forwardTerms[rank].push_back({i,factor});
                    auto* destination = gramFactors[i].data();
                    const auto* source = gramFactors[rank].data();
                    for (const auto& run : columnRuns)
                        for (size_t j = run.first; j < run.second; ++j) destination[j] -= factor * source[j];
                }
                gramFactors[i][rank] = 0;
            }
        }
        for (size_t i = 0; i < gramRank; ++i)
            for (size_t j = i + 1; j < gramRank; ++j)
                if (gramFactors[i][j] != 0) backwardTerms[i].push_back({j,gramFactors[i][j]});
    }

    bool solveGram(std::vector<double> rhs, std::vector<btScalar>& out) const {
        const size_t count = rows.size();
        for (size_t r = 0; r < count; ++r) rhs[r] *= gramScales[r];
        if (sparseFactor) {
            for (auto pivot : sparseOrder) for (const auto& term : sparseColumns[pivot]) rhs[term.first] -= term.second*rhs[pivot];
            for (size_t i = sparseOrder.size(); i-- > 0;) {
                const auto pivot = sparseOrder[i];
                double sum = rhs[pivot]/sparseDiagonal[pivot];
                for (const auto& term : sparseColumns[pivot]) sum -= term.second*rhs[term.first];
                rhs[pivot] = sum;
            }
            out.resize(count);
            for (size_t r = 0; r < count; ++r) {
                if (!std::isfinite(rhs[r])) return false;
                out[r] = rhs[r]*gramScales[r];
            }
            return true;
        }
        for (size_t rank = 0; rank < gramRank; ++rank) {
            std::swap(rhs[gramPivots[rank]],rhs[rank]);
            for (const auto& term : forwardTerms[rank]) rhs[term.first] -= term.second*rhs[rank];
        }
        for (size_t i = gramRank; i < count; ++i) if (std::abs(rhs[i])/gramScales[gramPermutation[i]] > 1e-5) {
            ++incompatibleBlocks;
            if (std::abs(rhs[i])/gramScales[gramPermutation[i]] > worstIncompatibility) {
                worstIncompatibility = std::abs(rhs[i])/gramScales[gramPermutation[i]]; incompatibleRow = gramPermutation[i];
            }
            return false;
        }
        std::vector<double> delta(count,0);
        for (size_t i = gramRank; i-- > 0;) {
            double sum = rhs[i];
            for (const auto& term : backwardTerms[i]) sum -= term.second * delta[term.first];
            delta[i] = sum / gramFactors[i][i];
        }
        out.assign(count,0);
        for (size_t i = 0; i < count; ++i) {
            if (!std::isfinite(delta[i])) return false;
            out[gramPermutation[i]] = delta[i]*gramScales[gramPermutation[i]];
        }
        return true;
    }

    bool blockDelta(std::vector<btScalar>& out) const {
        boundedRow = -1;
        blockRhs.resize(rows.size());
        for (size_t r = 0; r < rows.size(); ++r) {
            const auto& row = rows[r]; blockRhs[r] = row.target-speed(row)-row.compliance*row.impulse;
        }
        if (boundedProjection) for (size_t r : boundedRows) if (projectedBounds[r]) blockRhs[r] = 0;
        if (!solveGram(blockRhs,out)) return false;
        for (size_t r : boundedRows) if (!boundedProjection || !projectedBounds[r]) {
            const auto next = rows[r].impulse + out[r];
            if (next < rows[r].lower || next > rows[r].upper) {
                ++boundedBlocks;
                const auto excess = std::max(rows[r].lower-next,next-rows[r].upper);
                boundedRow = r;
                if (excess > worstBoundExcess) worstBoundExcess = excess;
                return false;
            }
        }
        return true;
    }

    // Contact right-hand sides are independent. Pack them into columns so the
    // compiler can vectorize across contacts without changing any one solve's
    // pivot, row order, multiplication or summation sequence.
    ROWS_VECTOR_KERNEL void projectContactBatch(std::vector<ProjectedContact>& batch,
                             const std::vector<std::vector<double>>& couplings,
                             std::vector<ProjectedContact>* destination = nullptr,bool keepZeroResponse = false) {
        auto& output = destination ? *destination : contacts;
        const size_t count = rows.size(), columns = batch.size();
        if (!columns) return;
        contactRhs.resize(count*columns); contactDeltas.assign(count*columns,0);
        auto& rhs = contactRhs; auto& delta = contactDeltas;
        for (size_t r = 0; r < count; ++r) for (size_t c = 0; c < columns; ++c)
            rhs[r*columns+c] = couplings[c][r]*gramScales[r];
        if (sparseFactor) {
            for (auto pivot : sparseOrder) for (const auto& term : sparseColumns[pivot]) {
                auto* destination = rhs.data()+term.first*columns;
                const auto* source = rhs.data()+pivot*columns;
                for (size_t c = 0; c < columns; ++c) destination[c] -= term.second*source[c];
            }
            for (size_t i = sparseOrder.size(); i-- > 0;) {
                const auto pivot = sparseOrder[i]; auto* destination = delta.data()+pivot*columns;
                for (size_t c = 0; c < columns; ++c) destination[c] = rhs[pivot*columns+c]/sparseDiagonal[pivot];
                for (const auto& term : sparseColumns[pivot]) {
                    const auto* source = delta.data()+term.first*columns;
                    for (size_t c = 0; c < columns; ++c) destination[c] -= term.second*source[c];
                }
            }
            for (size_t c = 0; c < columns; ++c) {
                auto& contact = batch[c]; contact.reaction.resize(count);
                for (size_t r = 0; r < count; ++r) contact.reaction[r] = delta[r*columns+c]*gramScales[r];
                double diagonal = response(contact.row,contact.row);
                for (size_t r = 0; r < count; ++r) diagonal -= couplings[c][r]*contact.reaction[r];
                contact.diagonal = diagonal;
                if (std::isfinite(diagonal) && (diagonal > SIMD_EPSILON || keepZeroResponse && diagonal >= -1e-10))
                    output.push_back(std::move(contact));
            }
            return;
        }
        for (size_t rank = 0; rank < gramRank; ++rank) {
            if (rank != gramPivots[rank]) for (size_t c = 0; c < columns; ++c)
                std::swap(rhs[rank*columns+c],rhs[gramPivots[rank]*columns+c]);
            for (const auto& term : forwardTerms[rank]) {
                auto* destination = rhs.data()+term.first*columns;
                const auto* source = rhs.data()+rank*columns;
                for (size_t c = 0; c < columns; ++c) destination[c] -= term.second*source[c];
            }
        }
        std::vector<bool> valid(columns,true);
        for (size_t r = gramRank; r < count; ++r) for (size_t c = 0; c < columns; ++c)
            if (std::abs(rhs[r*columns+c])/gramScales[gramPermutation[r]] > 1e-5) valid[c] = false;
        for (size_t i = gramRank; i-- > 0;) {
            auto* destination = delta.data()+i*columns;
            std::copy_n(rhs.data()+i*columns,columns,destination);
            for (const auto& term : backwardTerms[i]) {
                const auto* source = delta.data()+term.first*columns;
                for (size_t c = 0; c < columns; ++c) destination[c] -= term.second*source[c];
            }
            for (size_t c = 0; c < columns; ++c) destination[c] /= gramFactors[i][i];
        }
        for (size_t c = 0; c < columns; ++c) {
            if (!valid[c]) { std::vector<btScalar> ignored; solveGram(couplings[c],ignored); continue; }
            auto& contact = batch[c]; contact.reaction.assign(count,0);
            for (size_t r = 0; r < count; ++r) {
                if (!std::isfinite(delta[r*columns+c])) { valid[c] = false; break; }
                contact.reaction[gramPermutation[r]] = delta[r*columns+c]*gramScales[gramPermutation[r]];
            }
            if (!valid[c]) continue;
            double diagonal = response(contact.row,contact.row);
            for (size_t r = 0; r < count; ++r) diagonal -= couplings[c][r]*contact.reaction[r];
            contact.diagonal = diagonal;
        }
        for (size_t c = 0; c < columns; ++c)
            if (valid[c] && std::isfinite(batch[c].diagonal)
                && (batch[c].diagonal > SIMD_EPSILON || keepZeroResponse && batch[c].diagonal >= -1e-10))
                output.push_back(std::move(batch[c]));
    }

    double response(const Row& a, const Row& b) const {
        double value = 0;
        for (size_t i : a.activeTerms) {
            if (!b.terms[i].nonzero()) continue;
            double linear = 0,angular = 0;
            for (int axis = 0; axis < 3; ++axis) {
                linear += double(a.terms[i].linear[axis])*b.terms[i].linear[axis];
                angular += double(a.terms[i].angular[axis])*b.inverseSpin[i][axis];
            }
            value += double(participants[i]->getInvMass())*linear+angular;
        }
        return value;
    }

    ROWS_VECTOR_KERNEL void prepareBoundedReactions() {
        boundedReactions.clear(); boundedDiagonals.clear();
        if (!equalityBlock || !boundedProjection) return;
        // These RHS columns are independent. SIMD across the mechanical stops
        // retains each scalar solve's pivot and arithmetic order, including the
        // float conversion before the effective diagonal is accumulated.
        if (sparseFactor) {
            std::vector<size_t> projected;
            for (size_t r : boundedRows) if (projectedBounds[r]) projected.push_back(r);
            const size_t count = rows.size(), columns = projected.size();
            boundedReactions.assign(boundedRows.size(),std::vector<btScalar>(count,0));
            boundedDiagonals.assign(boundedRows.size(),0);
            if (!columns) return;
            contactRhs.resize(count*columns);
            auto& rhs = contactRhs;
            for (size_t r = 0; r < count; ++r) for (size_t c = 0; c < columns; ++c)
                rhs[r*columns+c] = projectedBounds[r] ? 0 : -gram[r][projected[c]]*gramScales[r];
            for (auto pivot : sparseOrder) for (const auto& term : sparseColumns[pivot]) {
                auto* destination = rhs.data()+term.first*columns;
                const auto* source = rhs.data()+pivot*columns;
                for (size_t c = 0; c < columns; ++c) destination[c] -= term.second*source[c];
            }
            for (size_t i = sparseOrder.size(); i-- > 0;) {
                const auto pivot = sparseOrder[i]; auto* destination = rhs.data()+pivot*columns;
                for (size_t c = 0; c < columns; ++c) destination[c] /= sparseDiagonal[pivot];
                for (const auto& term : sparseColumns[pivot]) {
                    const auto* source = rhs.data()+term.first*columns;
                    for (size_t c = 0; c < columns; ++c) destination[c] -= term.second*source[c];
                }
            }
            size_t c = 0;
            for (size_t b = 0; b < boundedRows.size(); ++b) {
                const auto r = boundedRows[b];
                if (!projectedBounds[r]) continue;
                auto& reaction = boundedReactions[b];
                for (size_t i = 0; i < count; ++i) {
                    if (!std::isfinite(rhs[i*columns+c])) { boundedReactions.clear(); return; }
                    reaction[i] = rhs[i*columns+c]*gramScales[i];
                }
                double diagonal = gram[r][r];
                for (size_t i = 0; i < count; ++i) diagonal += gram[r][i]*reaction[i];
                boundedDiagonals[b] = diagonal; ++c;
            }
            return;
        }
        for (size_t r : boundedRows) {
            if (!projectedBounds[r]) { boundedReactions.emplace_back(rows.size(),0); boundedDiagonals.push_back(0); continue; }
            std::vector<double> rhs(rows.size());
            for (size_t c = 0; c < rows.size(); ++c) rhs[c] = -gram[c][r];
            for (size_t b : boundedRows) if (projectedBounds[b]) rhs[b] = 0;
            std::vector<btScalar> reaction;
            if (!solveGram(rhs,reaction)) { boundedReactions.clear(); break; }
            double diagonal = gram[r][r];
            for (size_t c = 0; c < rows.size(); ++c) diagonal += gram[r][c]*reaction[c];
            boundedReactions.push_back(std::move(reaction)); boundedDiagonals.push_back(diagonal);
        }
    }

    void refreshBoundedProjections() {
        factorGram();
        prepareBoundedReactions();
        auto batch = contactCandidates;
        std::vector<std::vector<double>> couplings;
        for (const auto& contact : batch) {
            std::vector<double> coupling;
            for (const auto& row : rows) coupling.push_back(-response(row,contact.row));
            for (size_t r : boundedRows) if (projectedBounds[r]) coupling[r] = 0;
            couplings.push_back(std::move(coupling));
        }
        contacts.clear(); projectContactBatch(batch,couplings);
        projectedNormals.assign(m_tmpSolverContactConstraintPool.size(),false);
        for (const auto& contact : contacts) projectedNormals[contact.nativeIndex] = true;
        prepareFrictionResponses();
        cacheContactResponses();
    }

    void prepareFrictionResponses() {
        StageTimer timer(profile ? &frictionSetupSeconds : nullptr);
        std::vector<ProjectedContact> batch,projected;
        std::vector<std::vector<double>> couplings;
        for (size_t p = 0; p < frictionPairs.size(); ++p) {
            auto& pair = frictionPairs[p]; pair.projected = false;
            for (int axis = 0; axis < 2; ++axis) {
                pair.reactions[axis].assign(rows.size(),0);
                if (!equalityBlock) continue;
                ProjectedContact candidate; candidate.row = pair.rows[axis]; candidate.nativeIndex = p*2+axis;
                std::vector<double> coupling(rows.size());
                for (size_t r = 0; r < rows.size(); ++r) coupling[r] =
                    boundedProjection && projectedBounds[r] ? 0 : -response(rows[r],pair.rows[axis]);
                batch.push_back(std::move(candidate)); couplings.push_back(std::move(coupling));
            }
        }
        projectContactBatch(batch,couplings,&projected,true);
        std::vector<bool> valid(frictionPairs.size()*2,false);
        for (auto& candidate : projected) {
            valid[candidate.nativeIndex] = true;
            frictionPairs[candidate.nativeIndex/2].reactions[candidate.nativeIndex%2] = std::move(candidate.reaction);
        }
        for (size_t p = 0; p < frictionPairs.size(); ++p) {
            auto& pair = frictionPairs[p]; pair.projected = valid[p*2] && valid[p*2+1];
            for (int axis = 0; axis < 2; ++axis) for (int other = axis; other < 2; ++other) {
                double value = response(pair.rows[axis],pair.rows[other]);
                if (pair.projected) for (size_t r = 0; r < rows.size(); ++r)
                    value -= couplings[p*2+axis][r]*pair.reactions[other][r];
                pair.mass[axis == 0 ? other : 2] = value;
            }
            pair.wrenches.resize(participants.size()); pair.activeBodies.clear();
            if (pair.projected) for (size_t i = 0; i < participants.size(); ++i) {
                auto& wrench = pair.wrenches[i]; wrench.fill(0);
                for (int axis = 0; axis < 2; ++axis) {
                    const auto& term = pair.rows[axis].terms[i];
                    for (int component = 0; component < 3; ++component) {
                        wrench[axis*6+component] = term.linear[component];
                        wrench[axis*6+component+3] = term.angular[component];
                    }
                    for (const auto& term : participantTerms[i]) for (int component = 0; component < 6; ++component)
                        wrench[axis*6+component] += term.values[component]*pair.reactions[axis][term.row];
                }
                if (std::any_of(wrench.begin(),wrench.end(),[](double value) { return value != 0; })) pair.activeBodies.push_back(i);
            }
        }
    }

    void cacheContactResponses() {
        for (auto& contact : contacts) {
            contact.wrenches.resize(participants.size()); contact.activeBodies.clear();
            for (size_t i = 0; i < participants.size(); ++i) {
                const auto& term = contact.row.terms[i]; auto& wrench = contact.wrenches[i];
                for (int axis = 0; axis < 3; ++axis) { wrench[axis] = term.linear[axis]; wrench[axis+3] = term.angular[axis]; }
                for (const auto& term : participantTerms[i]) for (int axis = 0; axis < 6; ++axis)
                    wrench[axis] += term.values[axis]*contact.reaction[term.row];
                if (std::any_of(wrench.begin(),wrench.end(),[](double value) { return value != 0; })) contact.activeBodies.push_back(i);
            }
        }
    }

    /** Exact two-dimensional maximum-dissipation solve on the Euclidean
     * Coulomb disk. The multiplier projects in the actual effective-mass
     * metric, including off-diagonal terms, rather than radially clipping an
     * anisotropic unconstrained impulse. */
    static std::array<double,2> frictionDisk(double xx,double xy,double yy,double bx,double by,double radius) {
        if (!(radius > 0)) return {0,0};
        const auto scale = std::max({std::abs(xx),std::abs(xy),std::abs(yy),1e-30});
        const auto eigenMin = .5*(xx+yy-std::hypot(xx-yy,2*xy));
        // Roundoff can make a positive-semidefinite response very slightly
        // negative. Retain its rank with a scale-relative numerical floor.
        const auto floor = std::max(0.0,scale*1e-12-eigenMin);
        auto solve = [&](double multiplier) {
            const auto a = xx+floor+multiplier,c = yy+floor+multiplier;
            const auto determinant = a*c-xy*xy;
            return std::array<double,2>{(c*bx-xy*by)/determinant,(a*by-xy*bx)/determinant};
        };
        auto value = solve(0);
        if (std::hypot(value[0],value[1]) <= radius) return value;
        double low = 0,high = std::max(scale,std::hypot(bx,by)/radius);
        for (int i = 0; i < 64; ++i) {
            const auto middle = .5*(low+high); value = solve(middle);
            if (std::hypot(value[0],value[1]) > radius) low = middle; else high = middle;
        }
        return solve(high);
    }

    void solveFrictionPairs(btScalar& residual,bool blockSolved) {
        StageTimer timer(profile ? &frictionSolveSeconds : nullptr);
        for (size_t p = 0; p < frictionPairs.size();) {
            const auto& pair = frictionPairs[p];
            auto& first = m_tmpSolverContactFrictionConstraintPool[pair.first];
            auto& second = m_tmpSolverContactFrictionConstraintPool[pair.first+1];
            const auto oldX = double(first.m_appliedImpulse),oldY = double(second.m_appliedImpulse);
            const auto radius = std::max(0.0,double(first.m_friction)*double(m_tmpSolverContactConstraintPool[pair.normal].m_appliedImpulse));
            const auto projected = pair.projected && blockSolved;
            const auto xx = projected ? pair.mass[0] : response(pair.rows[0],pair.rows[0]);
            const auto xy = projected ? pair.mass[1] : response(pair.rows[0],pair.rows[1]);
            const auto yy = projected ? pair.mass[2] : response(pair.rows[1],pair.rows[1]);
            const auto cfmX = first.m_jacDiagABInv > 0 ? first.m_cfm/first.m_jacDiagABInv : 0;
            const auto cfmY = second.m_jacDiagABInv > 0 ? second.m_cfm/second.m_jacDiagABInv : 0;
            const auto candidate = frictionDisk(xx+cfmX,xy,yy+cfmY,
                xx*oldX+xy*oldY+pair.rows[0].target-speed(pair.rows[0]),
                xy*oldX+yy*oldY+pair.rows[1].target-speed(pair.rows[1]),radius);
            const btScalar nextX = candidate[0],nextY = candidate[1];
            const auto dx = double(nextX)-oldX,dy = double(nextY)-oldY;
            if (dx == 0 && dy == 0) { ++p; continue; }
            int newlyBounded = -1;
            if (projected && boundedProjection) for (size_t r : boundedRows) if (!projectedBounds[r]) {
                const auto impulse = rows[r].impulse+pair.reactions[0][r]*dx+pair.reactions[1][r]*dy;
                if (impulse < rows[r].lower || impulse > rows[r].upper) { newlyBounded = r; break; }
            }
            if (newlyBounded >= 0) {
                projectedBounds[newlyBounded] = true; refreshBoundedProjections();
                continue; // no impulse applied; retry with the saturated response
            }
            first.m_appliedImpulse = nextX; second.m_appliedImpulse = nextY;
            if (projected) {
                for (size_t r = 0; r < rows.size(); ++r) {
                    rows[r].impulse += pair.reactions[0][r]*dx+pair.reactions[1][r]*dy;
                }
                for (size_t i : pair.activeBodies) {
                    const auto& response = pair.wrenches[i]; double wrench[6];
                    for (int component = 0; component < 6; ++component)
                        wrench[component] = response[component]*dx+response[6+component]*dy;
                    addWrench(i,wrench);
                }
            } else {
                apply(pair.rows[0],dx); apply(pair.rows[1],dy);
            }
            residual = btMax(residual,btScalar(dx*dx+dy*dy));
            ++p;
        }
    }

    void prepareRow(Row& row) const {
        row.activeTerms.clear(); row.inverseSpin.assign(participants.size(),{});
        for (size_t i = 0; i < row.terms.size(); ++i) if (row.terms[i].nonzero()) {
            row.activeTerms.push_back(i);
            const auto& inertia = participants[i]->getInvInertiaTensorWorld();
            for (int axis = 0; axis < 3; ++axis)
                for (int component = 0; component < 3; ++component)
                    row.inverseSpin[i][axis] += double(inertia[axis][component])*row.terms[i].angular[component];
        }
    }

    btScalar baseSpeed(const Row& row) const {
        btScalar result = 0;
        for (size_t i = 0; i < indices.size(); ++i) {
            const auto& body = m_tmpSolverBodyPool[indices[i]];
            result += row.terms[i].linear.dot(body.m_linearVelocity + body.m_externalForceImpulse)
                + row.terms[i].angular.dot(body.m_angularVelocity + body.m_externalTorqueImpulse);
        }
        return result;
    }

protected:
    // Differentiate a point on an actually extending child surface, including
    // its material fraction along the segment. The real collision manifold and
    // scalar contact impulse are retained; normal AND friction reactions use
    // the same derivative. This is opt-in, test-world-only kinematics.
    bool extendContact(btSolverConstraint& row, const btManifoldPoint& point, Row& moving,btScalar dt) {
        if (extensions.empty() || row.m_jacDiagABInv <= 0) return false;
        const int ids[]{row.m_solverBodyIdA,row.m_solverBodyIdB};
        Term oldTerms[]{{row.m_contactNormal1,row.m_relpos1CrossNormal},
                        {row.m_contactNormal2,row.m_relpos2CrossNormal}};
        Term terms[]{oldTerms[0],oldTerms[1]};
        btScalar oldBase = 0, base = 0, diagonal = 0;
        bool changed = false;
        bool movingStation = false;
        Row extra; extra.terms.assign(participants.size(),{{0,0,0},{0,0,0}});
        for (int end = 0; end < 2; ++end) {
            auto& solverBody = m_tmpSolverBodyPool[ids[end]];
            auto* body = solverBody.m_originalBody;
            if (!body) continue;
            const auto it = std::find(participants.begin(),participants.end(),body);
            if (it != participants.end()) {
                const auto& extension = extensions[it-participants.begin()];
                if (extension.length != 0) {
                    const auto position = end == 0 ? point.getPositionWorldOnA() : point.getPositionWorldOnB();
                    terms[end] = mapSurface(it-participants.begin(),position,terms[end].linear,
                        [&](size_t i,const btVector3& linear,const btVector3& angular) {
                            extra.terms[i].linear += linear; extra.terms[i].angular += angular;
                        },movingStation);
                    changed = true;
                }
            }
            const auto velocity = solverBody.m_linearVelocity + solverBody.m_externalForceImpulse;
            const auto angular = solverBody.m_angularVelocity + solverBody.m_externalTorqueImpulse;
            oldBase += oldTerms[end].linear.dot(velocity) + oldTerms[end].angular.dot(angular);
            base += terms[end].linear.dot(velocity) + terms[end].angular.dot(angular);
            diagonal += body->getInvMass()*terms[end].linear.length2()
                + terms[end].angular.dot(body->getInvInertiaTensorWorld()*terms[end].angular);
        }
        if (movingStation) {
            moving = extra;
            for (int end = 0; end < 2; ++end) {
                auto* body = m_tmpSolverBodyPool[ids[end]].m_originalBody;
                if (!body || !body->getInvMass()) continue;
                const auto it = std::find(participants.begin(),participants.end(),body);
                if (it == participants.end()) { moving.terms.clear(); return false; }
                moving.terms[it-participants.begin()].linear += terms[end].linear;
                moving.terms[it-participants.begin()].angular += terms[end].angular;
            }
            base = 0; diagonal = 0;
            for (size_t i = 0; i < participants.size(); ++i) {
                const auto& body = *participants[i];
                const auto& solverBody = m_tmpSolverBodyPool[getOrInitSolverBody(*participants[i],dt)];
                const auto& term = moving.terms[i];
                base += term.linear.dot(solverBody.m_linearVelocity+solverBody.m_externalForceImpulse)
                    +term.angular.dot(solverBody.m_angularVelocity+solverBody.m_externalTorqueImpulse);
                diagonal += body.getInvMass()*term.linear.length2()+term.angular.dot(body.getInvInertiaTensorWorld()*term.angular);
            }
        }
        if (!changed || diagonal <= SIMD_EPSILON) return false;
        const auto target = row.m_rhs / row.m_jacDiagABInv + oldBase;
        const auto inverse = btScalar(1)/diagonal;
        const auto ratio = inverse/row.m_jacDiagABInv;
        // Stock conversion may already have warm-started the old rigid-point
        // row. Undo that guess and reapply it through the new point derivative.
        for (int end = 0; end < 2; ++end) {
            auto& solverBody = m_tmpSolverBodyPool[ids[end]];
            auto* body = solverBody.m_originalBody;
            if (!body || !body->getInvMass()) continue;
            solverBody.internalApplyImpulse(oldTerms[end].linear*body->getInvMass(),
                body->getInvInertiaTensorWorld()*oldTerms[end].angular,-btScalar(row.m_appliedImpulse));
            solverBody.internalApplyImpulse(terms[end].linear*body->getInvMass(),
                body->getInvInertiaTensorWorld()*terms[end].angular,btScalar(row.m_appliedImpulse));
        }
        row.m_contactNormal1 = terms[0].linear; row.m_relpos1CrossNormal = terms[0].angular;
        row.m_contactNormal2 = terms[1].linear; row.m_relpos2CrossNormal = terms[1].angular;
        auto* a = m_tmpSolverBodyPool[ids[0]].m_originalBody;
        auto* b = m_tmpSolverBodyPool[ids[1]].m_originalBody;
        row.m_angularComponentA = a ? a->getInvInertiaTensorWorld()*terms[0].angular : btVector3(0,0,0);
        row.m_angularComponentB = b ? b->getInvInertiaTensorWorld()*terms[1].angular : btVector3(0,0,0);
        row.m_rhs = (target-base)*inverse;
        row.m_rhsPenetration *= ratio; row.m_cfm *= ratio; row.m_jacDiagABInv = inverse;
        if (movingStation) {
            moving.target = target;
            // Restore the same warm-start impulse through every station source,
            // in addition to the two collider-body terms already applied above.
            for (size_t i = 0; i < participants.size(); ++i) {
                auto& body = *participants[i];
                m_tmpSolverBodyPool[getOrInitSolverBody(body,dt)].internalApplyImpulse(
                    extra.terms[i].linear*body.getInvMass(),body.getInvInertiaTensorWorld()*extra.terms[i].angular,btScalar(row.m_appliedImpulse));
            }
        }
        return true;
    }

    void convertContacts(btPersistentManifold** manifolds, int count, const btContactSolverInfo& info) override {
        StageTimer timer(profile ? &contactSeconds : nullptr);
        // Stock cache matching is positional only. A later triangle edge at
        // the same local point can overwrite a deeper face with a different
        // normal. Restore only accepted, current-frame face candidates, deepest
        // last; never manufacture an unobserved contact or carry an old shape.
        std::stable_sort(pendingFaceContacts.begin(),pendingFaceContacts.end(),[](const auto& a,const auto& b) {
            return a.point.getDistance() > b.point.getDistance();
        });
        for (const auto& candidate : pendingFaceContacts) {
            auto* manifold = candidate.manifold;
            if (std::find(manifolds,manifolds+count,manifold) == manifolds+count) continue;
            const auto& next = candidate.point;
            const int entry = manifold->getCacheEntry(next);
            if (entry < 0) { manifold->addManifoldPoint(next); continue; }
            auto& old = manifold->getContactPoint(entry);
            if (old.getDistance() <= next.getDistance()+1e-7) continue;
            const auto impulse = old.m_normalWorldOnB*btScalar(old.m_appliedImpulse)
                +old.m_lateralFrictionDir1*btScalar(old.m_appliedImpulseLateral1)
                +old.m_lateralFrictionDir2*btScalar(old.m_appliedImpulseLateral2);
            const auto normalImpulse = btMax(btScalar(0),impulse.dot(next.m_normalWorldOnB));
            const auto tangentImpulse = impulse-next.m_normalWorldOnB*normalImpulse;
            manifold->replaceContactPoint(next,entry);
            auto& installed = manifold->getContactPoint(entry);
            installed.m_appliedImpulse = normalImpulse;
            const auto bound = installed.m_combinedFriction*normalImpulse;
            installed.m_appliedImpulseLateral1 = btClamped(tangentImpulse.dot(installed.m_lateralFrictionDir1),-bound,bound);
            installed.m_appliedImpulseLateral2 = btClamped(tangentImpulse.dot(installed.m_lateralFrictionDir2),-bound,bound);
        }
        pendingFaceContacts.clear();
        // Inspect before integration: world manifold points after space.update
        // still belong to the pre-integration pose and cannot be compared with
        // the now-integrated hull to diagnose a stale collision surface.
        lastContactGeometry.assign(3,0);
        lastFaceCandidates = std::move(pendingFaceCandidates); pendingFaceCandidates.clear();
        lastGjkCandidates = std::move(pendingGjkCandidates); pendingGjkCandidates.clear();
        for (int m = 0; m < count; ++m) for (int p = 0; p < manifolds[m]->getNumContacts(); ++p) {
            const auto& point = manifolds[m]->getContactPoint(p);
            for (int end = 0; end < 2; ++end) {
                const auto* body = static_cast<const btCollisionObject*>(end == 0 ? manifolds[m]->getBody0() : manifolds[m]->getBody1());
                if (std::find(participants.begin(),participants.end(),body) == participants.end()) continue;
                const auto* shape = body->getCollisionShape();
                auto local = body->getWorldTransform().invXform(end == 0 ? point.getPositionWorldOnA() : point.getPositionWorldOnB());
                if (shape->isCompound()) {
                    const auto& compound = *static_cast<const btCompoundShape*>(shape);
                    if (compound.getNumChildShapes() != 1) continue;
                    local = compound.getChildTransform(0).invXform(local);
                    shape = compound.getChildShape(0);
                }
                if (shape->getShapeType() != CONVEX_HULL_SHAPE_PROXYTYPE) continue;
                const auto& hull = *static_cast<const btConvexHullShape*>(shape);
                const auto* poly = hull.getConvexPolyhedron();
                if (!poly) continue;
                btScalar distance = -BT_LARGE_FLOAT;
                for (int f = 0; f < poly->m_faces.size(); ++f) {
                    const auto& plane = poly->m_faces[f].m_plane;
                    distance = btMax(distance,btVector3(plane[0],plane[1],plane[2]).dot(local)+plane[3]);
                }
                ++lastContactGeometry[0];
                lastContactGeometry[1] = btMax(btScalar(lastContactGeometry[1]),btFabs(distance-hull.getMargin()));
                lastContactGeometry[2] = btMax(btScalar(lastContactGeometry[2]),-point.getDistance());
                const auto world = end == 0 ? point.getPositionWorldOnA() : point.getPositionWorldOnB();
                const auto normal = (end == 0 ? 1 : -1)*point.m_normalWorldOnB;
                const auto index = std::find(participants.begin(),participants.end(),body)-participants.begin();
                lastContactGeometry.insert(lastContactGeometry.end(),{jfloat(index),world.x(),world.y(),world.z(),
                    normal.x(),normal.y(),normal.z(),point.getDistance(),point.m_appliedImpulse});
            }
        }
        btSequentialImpulseConstraintSolver::convertContacts(manifolds,count,info);
        mappedNormals = 0; mappedFriction = 0;
        movingNormals.assign(m_tmpSolverContactConstraintPool.size(),{});
        movingFriction.assign(m_tmpSolverContactFrictionConstraintPool.size(),{});
        if (extensions.empty()) return;
        for (int i = 0; i < m_tmpSolverContactConstraintPool.size(); ++i) {
            auto& normal = m_tmpSolverContactConstraintPool[i];
            mappedNormals += extendContact(normal,*static_cast<btManifoldPoint*>(normal.m_originalContactPoint),movingNormals[i],info.m_timeStep);
        }
        for (int i = 0; i < m_tmpSolverContactFrictionConstraintPool.size(); ++i) {
            auto& friction = m_tmpSolverContactFrictionConstraintPool[i];
            const auto& normal = m_tmpSolverContactConstraintPool[friction.m_frictionIndex];
            mappedFriction += extendContact(friction,*static_cast<btManifoldPoint*>(normal.m_originalContactPoint),movingFriction[i],info.m_timeStep);
        }
    }

    btScalar solveGroupCacheFriendlyFinish(btCollisionObject** bodies,int count,const btContactSolverInfo& info) override {
        StageTimer timer(profile ? &finishSeconds : nullptr);
        if (active) {
            lastContactImpulses.assign(participants.size()*6+4,0);
            std::vector<double> contactTotals(participants.size()*6+4,0);
            const auto offset = participants.size()*6;
            lastContactImpulses[offset] = mappedNormals;
            lastContactImpulses[offset+1] = mappedFriction;
            auto record = [&](const btSolverConstraint& row,bool friction,const Row& moving) {
                const btScalar impulse = row.m_appliedImpulse;
                contactTotals[offset+(friction ? 3 : 2)] += btFabs(impulse);
                if (!moving.terms.empty()) {
                    for (size_t i = 0; i < participants.size(); ++i) for (int axis = 0; axis < 3; ++axis) {
                        contactTotals[i*6+axis] += double(moving.terms[i].linear[axis])*impulse;
                        contactTotals[i*6+axis+3] += double(moving.terms[i].angular[axis])*impulse;
                    }
                    return;
                }
                for (int end = 0; end < 2; ++end) {
                    const int id = end == 0 ? row.m_solverBodyIdA : row.m_solverBodyIdB;
                    auto it = std::find(indices.begin(),indices.end(),id);
                    if (it == indices.end()) continue;
                    const auto linear = end == 0 ? row.m_contactNormal1 : row.m_contactNormal2;
                    const auto angular = end == 0 ? row.m_relpos1CrossNormal : row.m_relpos2CrossNormal;
                    const auto participant = it-indices.begin();
                    for (int axis = 0; axis < 3; ++axis) {
                        contactTotals[participant*6+axis] += double(linear[axis])*impulse;
                        contactTotals[participant*6+axis+3] += double(angular[axis])*impulse;
                    }
                }
            };
            for (int i = 0; i < m_tmpSolverContactConstraintPool.size(); ++i) record(m_tmpSolverContactConstraintPool[i],false,movingNormals[i]);
            for (int i = 0; i < m_tmpSolverContactFrictionConstraintPool.size(); ++i) record(m_tmpSolverContactFrictionConstraintPool[i],true,movingFriction[i]);
            for (size_t i = 0; i < participants.size()*6; ++i) lastContactImpulses[i] = contactTotals[i];
            lastContactImpulses[offset+2] = contactTotals[offset+2]; lastContactImpulses[offset+3] = contactTotals[offset+3];
            lastContactImpulsesDp = contactTotals;
            lastContactImpulsesDp[offset] = mappedNormals;
            lastContactImpulsesDp[offset+1] = mappedFriction;
            // Midpoint impulse work is computed before integration, in the
            // same inertia frame and velocity state as this native solve.
            // [force work, contact work, row work, dK, impulse mismatch,
            //  normal work, friction work, then one work value per custom row].
            lastSolveWork.assign(rows.size()+7,0);
            lastPhysicalWork.assign(rows.size()+3,0);
            // Many passive rows have large, opposite work contributions. Keep
            // their audit sums in double, then convert once for the JNI view.
            // Actual impulses and integration are untouched.
            std::vector<double> solveWorkTotals(rows.size()+7,0),physicalWorkTotals(rows.size()+3,0);
            // Keep the legacy mixed maximum for historical comparisons, but
            // expose each dimensional quantity independently. The second
            // angular reconstruction uses local material inertia in double.
            lastMomentumAudit.assign(3+participants.size()*17,0);
            lastPreciseWork.fill(0);
            std::vector<btVector3> averageLinear,averageAngular;
            std::vector<btVector3> fullLinear,fullAngular;
            for (size_t i = 0; i < participants.size(); ++i) {
                const auto& solverBody = m_tmpSolverBodyPool[indices[i]];
                const auto& body = *participants[i];
                const auto inertia = body.getInvInertiaTensorWorld().inverse();
                const auto v0 = solverBody.m_linearVelocity;
                const auto w0 = solverBody.m_angularVelocity;
                const auto vf = v0+solverBody.m_externalForceImpulse;
                const auto wf = w0+solverBody.m_externalTorqueImpulse;
                const auto v1 = vf+solverBody.m_deltaLinearVelocity;
                const auto w1 = wf+solverBody.m_deltaAngularVelocity;
                averageLinear.push_back((vf+v1)*btScalar(.5));
                averageAngular.push_back((wf+w1)*btScalar(.5));
                fullLinear.push_back((v0+v1)*btScalar(.5));
                fullAngular.push_back((w0+w1)*btScalar(.5));
                const auto forceImpulse = solverBody.m_externalForceImpulse/body.getInvMass();
                const auto torqueImpulse = inertia*solverBody.m_externalTorqueImpulse;
                solveWorkTotals[0] += ((v0+vf)*btScalar(.5)).dot(forceImpulse)+((w0+wf)*btScalar(.5)).dot(torqueImpulse);
                const auto contactLinear = btVector3(lastContactImpulses[i*6],lastContactImpulses[i*6+1],lastContactImpulses[i*6+2]);
                const auto contactAngular = btVector3(lastContactImpulses[i*6+3],lastContactImpulses[i*6+4],lastContactImpulses[i*6+5]);
                physicalWorkTotals[0] += fullLinear.back().dot(forceImpulse)+fullAngular.back().dot(torqueImpulse);
                physicalWorkTotals[1] += fullLinear.back().dot(contactLinear)+fullAngular.back().dot(contactAngular);
                solveWorkTotals[1] += averageLinear.back().dot(contactLinear)+averageAngular.back().dot(contactAngular);
                solveWorkTotals[3] += btScalar(.5)*((v1.length2()-v0.length2())/body.getInvMass()+w1.dot(inertia*w1)-w0.dot(inertia*w0));
                double linearError = 0,angularError = 0,referenceAngularError = 0;
                const auto localInverse = body.getInvInertiaDiagLocal();
                const auto& basis = body.getWorldTransform().getBasis();
                // Diagnostic only: use the actual solved float endpoints but
                // double midpoint arithmetic and material-frame inertia. Keep
                // the older float reports untouched for historical comparison.
                auto kinetic = [&](const btVector3& v,const btVector3& w) {
                    double energy = 0;
                    for (int axis = 0; axis < 3; ++axis)
                        energy += .5*double(v[axis])*v[axis]/body.getInvMass();
                    for (int local = 0; local < 3; ++local) {
                        double spin = 0;
                        for (int axis = 0; axis < 3; ++axis) spin += double(basis[axis][local])*w[axis];
                        energy += .5*spin*spin/localInverse[local];
                    }
                    return energy;
                };
                lastPreciseWork[0] += kinetic(v1,w1)-kinetic(v0,w0);
                for (int axis = 0; axis < 3; ++axis) {
                    const auto linear = (double(v0[axis])+v1[axis])*.5;
                    const auto angular = (double(w0[axis])+w1[axis])*.5;
                    double torque = 0;
                    for (int local = 0; local < 3; ++local) for (int component = 0; component < 3; ++component)
                        torque += double(basis[axis][local])*basis[component][local]/localInverse[local]*solverBody.m_externalTorqueImpulse[component];
                    lastPreciseWork[1] += linear*double(solverBody.m_externalForceImpulse[axis])/body.getInvMass()+angular*torque;
                    lastPreciseWork[2] += linear*contactTotals[i*6+axis]+angular*contactTotals[i*6+axis+3];
                    for (const auto& row : rows)
                        lastPreciseWork[3] += row.impulse*(linear*row.terms[i].linear[axis]+angular*row.terms[i].angular[axis]);
                }
                const size_t audit = 3+i*17;
                for (int axis = 0; axis < 3; ++axis) {
                    double expectedLinear = contactTotals[i*6+axis],expectedAngular = contactTotals[i*6+axis+3];
                    for (const auto& row : rows) {
                        expectedLinear += double(row.terms[i].linear[axis])*row.impulse;
                        expectedAngular += double(row.terms[i].angular[axis])*row.impulse;
                    }
                    const auto actualLinear = double(solverBody.m_deltaLinearVelocity[axis])/body.getInvMass();
                    const auto difference = expectedLinear-actualLinear;
                    double actualAngular = 0,referenceAngular = 0;
                    for (int component = 0; component < 3; ++component) actualAngular += double(inertia[axis][component])*solverBody.m_deltaAngularVelocity[component];
                    for (int local = 0; local < 3; ++local) for (int component = 0; component < 3; ++component)
                        referenceAngular += double(basis[axis][local])*basis[component][local]/localInverse[local]*solverBody.m_deltaAngularVelocity[component];
                    lastMomentumAudit[audit+axis] = expectedLinear;
                    lastMomentumAudit[audit+3+axis] = actualLinear;
                    lastMomentumAudit[audit+6+axis] = expectedAngular;
                    lastMomentumAudit[audit+9+axis] = actualAngular;
                    lastMomentumAudit[audit+12+axis] = referenceAngular;
                    linearError += difference*difference; angularError += (expectedAngular-actualAngular)*(expectedAngular-actualAngular);
                    referenceAngularError += (expectedAngular-referenceAngular)*(expectedAngular-referenceAngular);
                }
                // Residuals in velocity units help assess numerical scale;
                // they do not replace the original acceptance thresholds.
                lastMomentumAudit[audit+15] = std::sqrt(linearError)*body.getInvMass();
                double angularVelocityError = 0;
                for (int axis = 0; axis < 3; ++axis) {
                    double error = -solverBody.m_deltaAngularVelocity[axis];
                    for (int component = 0; component < 3; ++component)
                        error += double(body.getInvInertiaTensorWorld()[axis][component])*lastMomentumAudit[audit+6+component];
                    angularVelocityError += error*error;
                }
                lastMomentumAudit[audit+16] = std::sqrt(angularVelocityError);
                lastMomentumAudit[0] = std::max(lastMomentumAudit[0],std::sqrt(linearError));
                lastMomentumAudit[1] = std::max(lastMomentumAudit[1],std::sqrt(angularError));
                lastMomentumAudit[2] = std::max(lastMomentumAudit[2],std::sqrt(referenceAngularError));
                lastSolveWork[4] = std::max(lastSolveWork[4],jfloat(std::sqrt(std::max(linearError,angularError))));
            }
            for (size_t r = 0; r < rows.size(); ++r) for (size_t i = 0; i < participants.size(); ++i) {
                const auto work = rows[r].impulse*(rows[r].terms[i].linear.dot(averageLinear[i])+rows[r].terms[i].angular.dot(averageAngular[i]));
                solveWorkTotals[2] += work; solveWorkTotals[7+r] += work;
                const auto physical = rows[r].impulse*(rows[r].terms[i].linear.dot(fullLinear[i])+rows[r].terms[i].angular.dot(fullAngular[i]));
                physicalWorkTotals[2] += physical; physicalWorkTotals[3+r] += physical;
            }
            lastPreciseWork[4] = lastPreciseWork[0]-lastPreciseWork[1]-lastPreciseWork[2]-lastPreciseWork[3];
            auto contactWork = [&](const btSolverConstraint& row,int slot,const Row& moving) {
                if (!moving.terms.empty()) {
                    for (size_t i = 0; i < participants.size(); ++i)
                        solveWorkTotals[slot] += btScalar(row.m_appliedImpulse)*(moving.terms[i].linear.dot(averageLinear[i])
                            +moving.terms[i].angular.dot(averageAngular[i]));
                    return;
                }
                for (int end = 0; end < 2; ++end) {
                    const auto it = std::find(indices.begin(),indices.end(),end == 0 ? row.m_solverBodyIdA : row.m_solverBodyIdB);
                    if (it == indices.end()) continue;
                    const auto index = it-indices.begin();
                    solveWorkTotals[slot] += btScalar(row.m_appliedImpulse)*(
                        (end == 0 ? row.m_contactNormal1 : row.m_contactNormal2).dot(averageLinear[index])
                        +(end == 0 ? row.m_relpos1CrossNormal : row.m_relpos2CrossNormal).dot(averageAngular[index]));
                }
            };
            for (int i = 0; i < m_tmpSolverContactConstraintPool.size(); ++i) contactWork(m_tmpSolverContactConstraintPool[i],5,movingNormals[i]);
            for (int i = 0; i < m_tmpSolverContactFrictionConstraintPool.size(); ++i) contactWork(m_tmpSolverContactFrictionConstraintPool[i],6,movingFriction[i]);
            for (size_t i = 0; i < lastSolveWork.size(); ++i) if (i != 4) lastSolveWork[i] = solveWorkTotals[i];
            for (size_t i = 0; i < lastPhysicalWork.size(); ++i) lastPhysicalWork[i] = physicalWorkTotals[i];
            // One diagnostic record per actual normal row: index, participant
            // A/B, point, normal, depth, impulse, free/projected diagonal,
            // target, split-impulse rhs and midpoint contact work. Read-only.
            lastContactRows.clear();
            lastContactSolveState.clear();
            auto recordContactState = [&](int kind,int index,const btSolverConstraint& native,const Row& mapped) {
                Row ordinary=mapped;
                const Row* row = &ordinary;
                if (mapped.terms.empty()) {
                    ordinary.terms.assign(participants.size(),{{0,0,0},{0,0,0}});
                    for (int end=0;end<2;++end) {
                        const auto it=std::find(indices.begin(),indices.end(),end==0 ? native.m_solverBodyIdA : native.m_solverBodyIdB);
                        if(it==indices.end()) continue;
                        ordinary.terms[it-indices.begin()] = end==0
                            ? Term{native.m_contactNormal1,native.m_relpos1CrossNormal}
                            : Term{native.m_contactNormal2,native.m_relpos2CrossNormal};
                    }
                    ordinary.target=native.m_rhs/native.m_jacDiagABInv+baseSpeed(ordinary);
                }
                prepareRow(ordinary);
                lastContactSolveState.insert(lastContactSolveState.end(),{double(kind),double(index),
                    double(native.m_appliedImpulse),double(row->target),double(speed(*row)),
                    double(native.m_cfm/native.m_jacDiagABInv),double(native.m_lowerLimit),double(native.m_upperLimit)});
            };
            for(int c=0;c<m_tmpSolverContactConstraintPool.size();++c)
                recordContactState(0,c,m_tmpSolverContactConstraintPool[c],movingNormals[c]);
            for(const auto& pair:frictionPairs) for(int axis=0;axis<2;++axis)
                recordContactState(1,pair.first+axis,m_tmpSolverContactFrictionConstraintPool[pair.first+axis],pair.rows[axis]);
            for (int c = 0; c < m_tmpSolverContactConstraintPool.size(); ++c) {
                const auto& native = m_tmpSolverContactConstraintPool[c];
                const auto& point = *static_cast<const btManifoldPoint*>(native.m_originalContactPoint);
                const auto a = std::find(indices.begin(),indices.end(),native.m_solverBodyIdA);
                const auto b = std::find(indices.begin(),indices.end(),native.m_solverBodyIdB);
                const auto projected = std::find_if(contacts.begin(),contacts.end(),[&](const auto& contact) { return contact.nativeIndex == c; });
                double work = 0;
                if (!movingNormals[c].terms.empty()) {
                    for (size_t i = 0; i < participants.size(); ++i)
                        work += double(native.m_appliedImpulse)*(movingNormals[c].terms[i].linear.dot(averageLinear[i])
                            +movingNormals[c].terms[i].angular.dot(averageAngular[i]));
                } else {
                    if (a != indices.end()) work += double(native.m_appliedImpulse)*(native.m_contactNormal1.dot(averageLinear[a-indices.begin()])
                        +native.m_relpos1CrossNormal.dot(averageAngular[a-indices.begin()]));
                    if (b != indices.end()) work += double(native.m_appliedImpulse)*(native.m_contactNormal2.dot(averageLinear[b-indices.begin()])
                        +native.m_relpos2CrossNormal.dot(averageAngular[b-indices.begin()]));
                }
                const auto p = point.getPositionWorldOnA(); const auto n = point.m_normalWorldOnB;
                lastContactRows.insert(lastContactRows.end(),{jfloat(c),a == indices.end() ? -1.f : jfloat(a-indices.begin()),
                    b == indices.end() ? -1.f : jfloat(b-indices.begin()),p.x(),p.y(),p.z(),n.x(),n.y(),n.z(),point.getDistance(),
                    native.m_appliedImpulse,1/native.m_jacDiagABInv,projected == contacts.end() ? -1.f : projected->diagonal,
                    projected == contacts.end() ? 0.f : projected->row.target,native.m_rhsPenetration,jfloat(work)});
            }
        }
        return btSequentialImpulseConstraintSolver::solveGroupCacheFriendlyFinish(bodies,count,info);
    }

    btScalar solveGroupCacheFriendlySetup(btCollisionObject** bodies, int count,
        btPersistentManifold** manifolds, int manifoldCount, btTypedConstraint** constraints, int constraintCount,
        const btContactSolverInfo& info, btIDebugDraw* debug) override {
        StageTimer timer(profile ? &setupSeconds : nullptr);
        if (profile) ++profileSteps;
        // Freeze the source frame's actual cut normal at this native solve.
        // Its infinitesimal angular dependence remains in contact reactions.
        refreshSurfaceFrames();
        auto result = btSequentialImpulseConstraintSolver::solveGroupCacheFriendlySetup(
            bodies, count, manifolds, manifoldCount, constraints, constraintCount, info, debug);
        active = false; contacts.clear(); frictionPairs.clear(); pairedFriction.clear();
        if (participants.empty() || std::find(bodies, bodies + count, participants.front()) == bodies + count) return result;
        indices.clear();
        for (auto* body : participants) {
            if (body->getInvMass() && std::find(bodies, bodies + count, body) == bodies + count) {
                invalidIsland = true;
                return result;
            }
            indices.push_back(getOrInitSolverBody(*body, info.m_timeStep));
        }
        active = true;
        if (constrainedRecovery) for (int c = 0; c < m_tmpSolverContactConstraintPool.size(); ++c) {
            auto& contact = m_tmpSolverContactConstraintPool[c];
            if (contact.m_rhsPenetration == 0 || contact.m_jacDiagABInv <= 0) continue;
            if (movingNormals[c].terms.empty() && !(equalityBlock && contactProjection && contact.m_cfm == 0)) continue;
            bool complete = true;
            for (int id : {contact.m_solverBodyIdA,contact.m_solverBodyIdB})
                if (std::find(indices.begin(),indices.end(),id) == indices.end()
                    && !m_tmpSolverBodyPool[id].m_invMass.fuzzyZero()) complete = false;
            if (!complete) continue;
            // Bullet's stock split solver moves just the two collider bodies,
            // outside both material geometry and mechanism reactions. Preserve
            // the authored recovery target, but solve it as an actual normal
            // impulse through the same full Jacobian as support. This also
            // makes its motion and work observable in ordinary body readback.
            const auto recovery = contact.m_rhsPenetration;
            contact.m_rhs += recovery; contact.m_rhsPenetration = 0;
            if (!movingNormals[c].terms.empty()) movingNormals[c].target += recovery/contact.m_jacDiagABInv;
        }
        boundedRows.clear();
        for (size_t r = 0; r < rows.size(); ++r)
            if (rows[r].lower > -std::numeric_limits<btScalar>::max() || rows[r].upper < std::numeric_limits<btScalar>::max())
                boundedRows.push_back(r);
        projectedBounds.assign(rows.size(),false);
        // Unsaturated compliant springs stay in the simultaneous block. A
        // force-bound violation moves that coordinate into the bounded solve.
        if (boundedProjection) for (size_t r : boundedRows) projectedBounds[r] = rows[r].compliance == 0;
        bodyResponses.resize(participants.size());
        for (size_t i = 0; i < participants.size(); ++i) {
            bodyResponses[i].inverseMass = participants[i]->getInvMass();
            for (int column = 0; column < 3; ++column) {
                for (int axis = 0; axis < 3; ++axis)
                    bodyResponses[i].inertiaColumns[column][axis] = participants[i]->getInvInertiaTensorWorld()[axis][column];
                bodyResponses[i].inertiaColumns[column][3] = 0;
            }
        }
        for (auto& row : rows) prepareRow(row);
        for (auto& row : movingNormals) prepareRow(row);
        for (auto& row : movingFriction) prepareRow(row);
        velocityRemainders.assign(participants.size(),{});
        participantRows.assign(participants.size(),{});
        participantTerms.assign(participants.size(),{});
        for (size_t r = 0; r < rows.size(); ++r) for (size_t i = 0; i < participants.size(); ++i)
            if (rows[r].terms[i].nonzero()) {
                participantRows[i].push_back(r);
                const auto& t = rows[r].terms[i];
                participantTerms[i].push_back({r,{t.linear.x(),t.linear.y(),t.linear.z(),t.angular.x(),t.angular.y(),t.angular.z()}});
            }
        for (auto& row : rows) {
            row.impulse = 0; row.diagonal = row.compliance;
            for (size_t i = 0; i < participants.size(); ++i) {
                const auto& t = row.terms[i]; const auto& body = *participants[i];
                row.diagonal += body.getInvMass() * t.linear.length2()
                    + t.angular.dot(body.getInvInertiaTensorWorld() * t.angular);
            }
        }
        {
        StageTimer timer(profile ? &gramSeconds : nullptr);
        gram.resize(rows.size());
        for (auto& row : gram) { row.resize(rows.size()); std::fill(row.begin(),row.end(),0); }
        if (equalityBlock) for (size_t r = 0; r < rows.size(); ++r) for (size_t c = 0; c <= r; ++c) {
            gram[r][c] = gram[c][r] = response(rows[r],rows[c]);
            if (r == c) gram[r][c] += rows[r].compliance;
        }
        }
        if (equalityBlock) {
            factorGram();
            if (boundedProjection) for (size_t attempt = 0; attempt < boundedRows.size(); ++attempt) {
                std::vector<btScalar> trial;
                if (blockDelta(trial)) break;
                if (boundedRow < 0 || projectedBounds[boundedRow]) break;
                projectedBounds[boundedRow] = true;
                factorGram();
            }
        }
        prepareBoundedReactions();
        // Optional experiment: solve each real normal contact in the equality
        // block's constrained inverse mass. Reaction impulses stay inside this
        // iteration, alongside stock joints/friction; no post-solve projection.
        StageTimer projectionTimer(profile ? &projectionSeconds : nullptr);
        std::vector<ProjectedContact> batch;
        std::vector<std::vector<double>> couplings;
        if (equalityBlock && contactProjection) for (int c = 0; c < m_tmpSolverContactConstraintPool.size(); ++c) {
            const auto& native = m_tmpSolverContactConstraintPool[c];
            ProjectedContact contact; contact.nativeIndex = c;
            contact.row.terms.assign(participants.size(),{{0,0,0},{0,0,0}});
            bool supported = native.m_cfm == 0 && native.m_jacDiagABInv > 0;
            for (int end = 0; end < 2; ++end) {
                const auto id = end == 0 ? native.m_solverBodyIdA : native.m_solverBodyIdB;
                auto it = std::find(indices.begin(),indices.end(),id);
                if (it == indices.end()) {
                    if (!m_tmpSolverBodyPool[id].m_invMass.fuzzyZero()) supported = false;
                    continue;
                }
                contact.row.terms[it-indices.begin()] = end == 0
                    ? Term{native.m_contactNormal1,native.m_relpos1CrossNormal}
                    : Term{native.m_contactNormal2,native.m_relpos2CrossNormal};
            }
            if (!movingNormals[c].terms.empty()) contact.row.terms = movingNormals[c].terms;
            if (!supported) continue;
            prepareRow(contact.row);
            contact.row.target = native.m_rhs / native.m_jacDiagABInv + baseSpeed(contact.row);
            std::vector<double> coupling;
            for (const auto& row : rows) coupling.push_back(-response(row,contact.row));
            if (boundedProjection) for (size_t r : boundedRows) if (projectedBounds[r]) coupling[r] = 0;
            couplings.push_back(std::move(coupling)); batch.push_back(std::move(contact));
        }
        contactCandidates = batch;
        projectContactBatch(batch,couplings);
        projectedNormals.assign(m_tmpSolverContactConstraintPool.size(),false);
        for (const auto& contact : contacts) projectedNormals[contact.nativeIndex] = true;
        frictionPairs.clear(); pairedFriction.assign(m_tmpSolverContactFrictionConstraintPool.size(),false);
        if (coupledFriction && (info.m_solverMode & SOLVER_USE_2_FRICTION_DIRECTIONS))
        for (int normal = 0; normal < m_tmpSolverContactConstraintPool.size(); ++normal) {
            const int first = m_tmpSolverContactConstraintPool[normal].m_frictionIndex;
            if (first < 0 || first+1 >= m_tmpSolverContactFrictionConstraintPool.size()) continue;
            // Authored frictionless wheel/belt contacts still carry their real
            // normal load. Their two identically zero tangential impulses need
            // no disk response, factorization RHS or cached reaction wrench.
            if (m_tmpSolverContactFrictionConstraintPool[first].m_friction == 0
                && m_tmpSolverContactFrictionConstraintPool[first+1].m_friction == 0
                && m_tmpSolverContactFrictionConstraintPool[first].m_appliedImpulse == 0
                && m_tmpSolverContactFrictionConstraintPool[first+1].m_appliedImpulse == 0) continue;
            FrictionPair pair; pair.normal = normal; pair.first = first;
            bool complete = true;
            for (int axis = 0; axis < 2; ++axis) {
                const auto& native = m_tmpSolverContactFrictionConstraintPool[first+axis];
                auto& row = pair.rows[axis]; row.terms.assign(participants.size(),{{0,0,0},{0,0,0}});
                if (native.m_frictionIndex != normal || native.m_jacDiagABInv <= 0) { complete = false; break; }
                for (int end = 0; end < 2; ++end) {
                    const auto id = end == 0 ? native.m_solverBodyIdA : native.m_solverBodyIdB;
                    const auto it = std::find(indices.begin(),indices.end(),id);
                    if (it == indices.end()) {
                        if (!m_tmpSolverBodyPool[id].m_invMass.fuzzyZero()) complete = false;
                    } else {
                        row.terms[it-indices.begin()] = end == 0 ? Term{native.m_contactNormal1,native.m_relpos1CrossNormal}
                            : Term{native.m_contactNormal2,native.m_relpos2CrossNormal};
                    }
                }
                if (!movingFriction[first+axis].terms.empty()) row = movingFriction[first+axis];
                else row.target = native.m_rhs/native.m_jacDiagABInv+baseSpeed(row);
                prepareRow(row);
            }
            if (complete) { frictionPairs.push_back(std::move(pair)); pairedFriction[first] = pairedFriction[first+1] = true; }
        }
        prepareFrictionResponses();
        cacheContactResponses();
        return result;
    }

    btScalar solveSingleIteration(int iteration, btCollisionObject** bodies, int count,
        btPersistentManifold** manifolds, int manifoldCount, btTypedConstraint** constraints, int constraintCount,
        const btContactSolverInfo& info, btIDebugDraw* debug) override {
        StageTimer timer(profile ? &iterationSeconds : nullptr);
        // A native contact holds only two collider bodies. When its moving
        // endpoint depends on another material body, retain the native manifold
        // impulse/writeback but solve that row here with all participant terms.
        auto suspend = [&](auto& pool,const auto& mapped,bool normals,auto& saved) {
            saved.resize(pool.size());
            if (active) for (int i = 0; i < pool.size(); ++i) if (!mapped[i].terms.empty() || (normals ? projectedNormals[i] : pairedFriction[i])) {
                auto& row = pool[i];
                saved[i] = {row.m_jacDiagABInv,row.m_rhs,row.m_rhsPenetration,row.m_cfm,btScalar(row.m_appliedImpulse)};
                row.m_jacDiagABInv = row.m_rhs = row.m_rhsPenetration = row.m_cfm = 0;
                row.m_appliedImpulse = 0;
            }
        };
        suspend(m_tmpSolverContactConstraintPool,movingNormals,true,savedNormals);
        suspend(m_tmpSolverContactFrictionConstraintPool,movingFriction,false,savedFriction);
        auto residual = btSequentialImpulseConstraintSolver::solveSingleIteration(iteration,
            bodies, count, manifolds, manifoldCount, constraints, constraintCount, info, debug);
        if (!active) return residual;
        auto resume = [&](auto& pool,const auto& mapped,const auto& saved,bool normals) {
            for (int i = 0; i < pool.size(); ++i) if (!mapped[i].terms.empty() || (normals ? projectedNormals[i] : pairedFriction[i])) {
                auto& row = pool[i];
                row.m_jacDiagABInv = saved[i].diagonal; row.m_rhs = saved[i].rhs;
                row.m_rhsPenetration = saved[i].penetration; row.m_cfm = saved[i].cfm;
                row.m_appliedImpulse = saved[i].impulse;
            }
        };
        resume(m_tmpSolverContactConstraintPool,movingNormals,savedNormals,true);
        resume(m_tmpSolverContactFrictionConstraintPool,movingFriction,savedFriction,false);
        auto solveMoving = [&](auto& pool,const auto& mapped,bool friction) {
            for (int i = 0; i < pool.size(); ++i) if (!mapped[i].terms.empty()) {
                if (friction && pairedFriction[i]) continue;
                // A projected normal already uses the complete constrained
                // response below. Solving it freely first doubles its work and
                // then cancels most of that impulse through the equality block.
                if (!friction && projectedNormals[i]) continue;
                auto& native = pool[i];
                const auto& row = mapped[i];
                if (friction) {
                    const auto normal = m_tmpSolverContactConstraintPool[native.m_frictionIndex].m_appliedImpulse;
                    native.m_lowerLimit = -native.m_friction*normal;
                    native.m_upperLimit = native.m_friction*normal;
                }
                const btScalar old = native.m_appliedImpulse;
                const auto next = btScalar(std::clamp(double(old)+(row.target-speed(row))*native.m_jacDiagABInv-old*native.m_cfm,
                    double(native.m_lowerLimit),double(native.m_upperLimit)));
                native.m_appliedImpulse = next;
                apply(row,next-old); residual = btMax(residual,(next-old)*(next-old));
            }
        };
        {
        StageTimer timer(profile ? &movingSeconds : nullptr);
        solveMoving(m_tmpSolverContactConstraintPool,movingNormals,false);
        solveMoving(m_tmpSolverContactFrictionConstraintPool,movingFriction,true);
        }
        auto& deltas = blockDeltas;
        bool solved = false;
        {
        StageTimer timer(profile ? &blockSeconds : nullptr);
        solved = equalityBlock && blockDelta(deltas);
        if (equalityBlock && boundedProjection) for (size_t attempt = 0; !solved && attempt < boundedRows.size(); ++attempt) {
            if (boundedRow < 0 || projectedBounds[boundedRow]) break;
            projectedBounds[boundedRow] = true;
            refreshBoundedProjections();
            solved = blockDelta(deltas);
        }
        }
        if (solved) {
            StageTimer timer(profile ? &projectedSeconds : nullptr);
            ++blockSolves;
            for (size_t r = 0; r < rows.size(); ++r) {
                rows[r].impulse += deltas[r];
                if (!sparseFactor) apply(rows[r],deltas[r]);
                residual = btMax(residual,deltas[r] * deltas[r]);
            }
            if (sparseFactor) applyBlock(deltas);
            if (boundedProjection) {
                // Saturating springs and unilateral stops share this iteration
                // with contacts. Each real impulse carries all equality
                // reactions and lever arms; no velocity/position projection.
                for (size_t b = 0; b < boundedRows.size(); ++b) {
                    const auto r = boundedRows[b]; auto& row = rows[r];
                    if (!projectedBounds[r]) continue;
                    const bool projected = boundedReactions.size() == boundedRows.size();
                    const double diagonal = projected ? boundedDiagonals[b] : row.diagonal;
                    if (!(diagonal > 1e-12) || !std::isfinite(diagonal)) continue;
                    const double next = std::clamp(row.impulse+(row.target-speed(row)-row.compliance*row.impulse)/diagonal,
                        double(row.lower),double(row.upper));
                    const double delta = next-row.impulse;
                    if (delta == 0) continue;
                    int newlyBounded = -1;
                    if (projected) for (size_t r : boundedRows) if (!projectedBounds[r]) {
                        const auto nextImpulse = rows[r].impulse+boundedReactions[b][r]*delta;
                        if (nextImpulse < rows[r].lower || nextImpulse > rows[r].upper) { newlyBounded = r; break; }
                    }
                    if (newlyBounded >= 0) {
                        projectedBounds[newlyBounded] = true;
                        refreshBoundedProjections();
                        b = size_t(-1); continue;
                    }
                    row.impulse = next;
                    if (projected) {
                        projectedReactions.resize(rows.size());
                        for (size_t c = 0; c < rows.size(); ++c) {
                            projectedReactions[c] = boundedReactions[b][c]*delta;
                            rows[c].impulse += projectedReactions[c];
                        }
                        projectedReactions[r] = delta;
                        applyBlock(projectedReactions);
                    } else apply(row,delta);
                    residual = btMax(residual,btScalar(delta*delta));
                }
            }
            for (size_t c = 0; c < contacts.size();) {
                const auto& contact = contacts[c];
                auto& native = m_tmpSolverContactConstraintPool[contact.nativeIndex];
                const btScalar old = native.m_appliedImpulse;
                auto next = btScalar(std::clamp(double(old) + (contact.row.target - speed(contact.row)) / contact.diagonal,
                    double(native.m_lowerLimit),double(native.m_upperLimit)));
                auto delta = next - old;
                // A clamped, inactive contact has no wrench or scalar impulse
                // update. Avoid traversing the full mechanism for exact zero.
                if (delta == 0) { ++c; continue; }
                btScalar scale = 1;
                int newlyBounded = -1;
                for (size_t r : boundedRows) if (!boundedProjection || !projectedBounds[r]) {
                    const auto change = contact.reaction[r] * delta;
                    const auto nextImpulse = rows[r].impulse + change;
                    if (boundedProjection && (nextImpulse < rows[r].lower || nextImpulse > rows[r].upper)) {
                        newlyBounded = r; break;
                    }
                    if (change > 0) scale = std::min(double(scale),(rows[r].upper-rows[r].impulse)/change);
                    else if (change < 0) scale = std::min(double(scale),(rows[r].lower-rows[r].impulse)/change);
                }
                if (newlyBounded >= 0) {
                    projectedBounds[newlyBounded] = true;
                    refreshBoundedProjections();
                    c = 0; // no contact impulse was applied; reconsider all in the new response
                    continue;
                }
                delta *= btClamped(scale,btScalar(0),btScalar(1));
                native.m_appliedImpulse = old + delta;
                for (size_t r = 0; r < rows.size(); ++r) {
                    const auto change = contact.reaction[r] * delta;
                    rows[r].impulse += change;
                }
                for (size_t i : contact.activeBodies) {
                    double wrench[6];
                    for (int axis = 0; axis < 6; ++axis) wrench[axis] = contact.wrenches[i][axis]*delta;
                    addWrench(i,wrench);
                }
                ++projectedSolves;
                residual = btMax(residual,delta * delta);
                ++c;
            }
            solveFrictionPairs(residual,true);
            return residual;
        }
        if (equalityBlock) ++blockFallbacks;
        for (auto& row : rows) {
            if (row.diagonal < SIMD_EPSILON) continue;
            const auto next = std::clamp(row.impulse+(row.target-speed(row)-row.compliance*row.impulse)/row.diagonal,double(row.lower),double(row.upper));
            const auto delta = next - row.impulse;
            row.impulse = next;
            apply(row,delta);
            residual = btMax(residual,btScalar(delta * delta));
        }
        solveFrictionPairs(residual,false);
        return residual;
    }
};

// A real narrow-phase alternative for a nearly parallel convex face and one
// installed terrain triangle. Clip the actual face by the triangle's three
// side planes and retain both shape margins. Edge/vertex cases use stock GJK.
class FaceTriangleAlgorithm final : public btConvexConvexAlgorithm {
    RowSolver& audit;
    btConvexPenetrationDepthSolver* penetration;
public:
    FaceTriangleAlgorithm(const btCollisionAlgorithmConstructionInfo& ci,const btCollisionObjectWrapper* a,
        const btCollisionObjectWrapper* b,btConvexPenetrationDepthSolver* penetration,int perturbations,int minimum,RowSolver& audit)
        // Actual face clipping supplies multipoint support. Stock orientation
        // perturbations rotate the geometry then map the point back without
        // mapping its normal to either installed support. On a short skew hull
        // this can invent an approaching edge contact several millimetres from
        // both normal supports. Keep the unperturbed rounded-margin GJK query.
        : btConvexConvexAlgorithm(ci.m_manifold,ci,a,b,penetration,0,0),audit(audit),penetration(penetration) {}

    void processCollision(const btCollisionObjectWrapper* a,const btCollisionObjectWrapper* b,
        const btDispatcherInfo& info,btManifoldResult* result) override {
        // Preserve rounded-margin edge/vertex contacts. Face-interior clipping
        // supplements them; it cannot replace their real support at a crest.
        btConvexConvexAlgorithm::processCollision(a,b,info,result);
        auto fallback = [] { };
        if (a->getCollisionShape()->getShapeType() != CONVEX_HULL_SHAPE_PROXYTYPE
            || b->getCollisionShape()->getShapeType() != TRIANGLE_SHAPE_PROXYTYPE || !getManifold()) { fallback(); return; }
        const auto& hull = *static_cast<const btConvexHullShape*>(a->getCollisionShape());
        const auto* poly = hull.getConvexPolyhedron();
        if (!poly) { fallback(); return; }
        const auto& triangle = *static_cast<const btTriangleShape*>(b->getCollisionShape());
        const auto it = std::find(audit.participants.begin(),audit.participants.end(),a->getCollisionObject());
        for (int i = 0; i < getManifold()->getNumContacts(); ++i) {
            const auto& point = getManifold()->getContactPoint(i);
            if (point.m_index1 != b->m_index || point.m_partId1 != b->m_partId) continue;
            const auto& normal = point.m_normalWorldOnB;
            const auto hullSupport = a->getWorldTransform()*hull.localGetSupportingVertex(-normal*a->getWorldTransform().getBasis());
            const auto triangleSupport = b->getWorldTransform()*triangle.localGetSupportingVertex(normal*b->getWorldTransform().getBasis());
            audit.pendingGjkCandidates.insert(audit.pendingGjkCandidates.end(),{jfloat(it-audit.participants.begin()),jfloat(b->m_index),
                point.getPositionWorldOnA().x(),point.getPositionWorldOnA().y(),point.getPositionWorldOnA().z(),
                normal.x(),normal.y(),normal.z(),point.getDistance(),
                normal.dot(point.getPositionWorldOnA()-hullSupport),normal.dot(triangleSupport-point.getPositionWorldOnB())});
        }
        btVector3 vertices[3];
        for (int i = 0; i < 3; ++i) vertices[i] = b->getWorldTransform()*triangle.m_vertices1[i];
        auto normal = (vertices[1]-vertices[0]).cross(vertices[2]-vertices[0]);
        if (normal.length2() < SIMD_EPSILON*SIMD_EPSILON) { fallback(); return; }
        normal.normalize();
        // The finite-triangle witness determines only which side is touching.
        // Its normal may be an edge direction even during a real face overlap,
        // so it must not gate clipping by normal similarity. Conversely an
        // upper-face-only sliver at a mesh diagonal cannot flip the contact to
        // the back side merely because the lower face has no clipped polygon.
        btVoronoiSimplexSolver simplex;
        btGjkPairDetector detector(&hull,&triangle,&simplex,penetration);
        btGjkPairDetector::ClosestPointInput input;
        input.m_transformA = a->getWorldTransform(); input.m_transformB = b->getWorldTransform();
        const auto threshold = getManifold()->getContactBreakingThreshold()+result->m_closestPointDistanceThreshold;
        const auto range = hull.getMargin()+triangle.getMargin()+threshold;
        input.m_maximumDistanceSquared = range*range;
        btPointCollector witness;
        detector.getClosestPoints(input,witness,info.m_debugDraw);
        if (!witness.m_hasResult || btFabs(normal.dot(witness.m_normalOnBInWorld)) < 1e-4) return;
        if (normal.dot(witness.m_normalOnBInWorld) < 0) normal = -normal;
        std::vector<btVector3> polygon;
        {
            const auto candidateNormal = normal;
            int incident = -1; btScalar cosine = 0;
            for (int i = 0; i < poly->m_faces.size(); ++i) {
                const auto& face = poly->m_faces[i];
                const auto alignment = (a->getWorldTransform().getBasis()*btVector3(face.m_plane[0],face.m_plane[1],face.m_plane[2])).dot(candidateNormal);
                if (alignment < cosine) { cosine = alignment; incident = i; }
            }
            if (incident < 0 || cosine > -.98) return;
            std::vector<btVector3> candidate;
            const auto& indices = poly->m_faces[incident].m_indices;
            for (int i = 0; i < indices.size(); ++i) candidate.push_back(a->getWorldTransform()*poly->m_vertices[indices[i]]);
            for (int edge = 0; edge < 3 && !candidate.empty(); ++edge) {
                const auto& origin = vertices[edge];
                auto side = normal.cross(vertices[(edge+1)%3]-origin).normalized();
                if (side.dot(vertices[(edge+2)%3]-origin) < 0) side = -side;
                std::vector<btVector3> clipped;
                auto previous = candidate.back(); auto before = side.dot(previous-origin);
                for (const auto& current : candidate) {
                    const auto distance = side.dot(current-origin);
                    if ((before >= 0) != (distance >= 0)) clipped.push_back(previous+(current-previous)*(before/(before-distance)));
                    if (distance >= 0) clipped.push_back(current);
                    previous = current; before = distance;
                }
                candidate = std::move(clipped);
            }
            polygon = std::move(candidate);
        }
        if (polygon.empty()) { fallback(); return; }
        auto* manifold = const_cast<btPersistentManifold*>(getManifold());
        result->setPersistentManifold(manifold);
        const auto marginA = hull.getMargin(), marginB = triangle.getMargin();
        for (const auto& point : polygon) {
            const auto distance = normal.dot(point-vertices[0]);
            if (distance-marginA-marginB <= threshold) {
                const auto contact = point+normal*(marginB-distance);
                const bool valid = b->getCollisionObject()->getCollisionShape()->isValidContact(
                    b->getCollisionObject()->getWorldTransform().invXform(contact),b->m_partId,b->m_index);
                const auto it = std::find(audit.participants.begin(),audit.participants.end(),a->getCollisionObject());
                audit.pendingFaceCandidates.insert(audit.pendingFaceCandidates.end(),{
                    jfloat(it-audit.participants.begin()),jfloat(b->m_index),point.x(),point.y(),point.z(),normal.x(),normal.y(),normal.z(),
                    distance-marginA-marginB,valid ? 1.f : 0.f});
                result->addContactPoint(normal,point+normal*(marginB-distance),distance-marginA-marginB);
                const auto localA = a->getCollisionObject()->getWorldTransform().invXform(point-normal*marginA);
                for (int i = 0; i < manifold->getNumContacts(); ++i) {
                    const auto& accepted = manifold->getContactPoint(i);
                    if (accepted.m_localPointA.distance2(localA) < 1e-10
                        && accepted.m_normalWorldOnB.dot(normal) > .9999f) {
                        auto copy = accepted; copy.m_userPersistentData = nullptr;
                        audit.pendingFaceContacts.push_back({manifold,copy}); break;
                    }
                }
            }
        }
    }
};

struct FaceTriangleFactory final : btCollisionAlgorithmCreateFunc {
    btConvexConvexAlgorithm::CreateFunc* original;
    RowSolver& audit;
    FaceTriangleFactory(btConvexConvexAlgorithm::CreateFunc* value,RowSolver& audit) : original(value),audit(audit) {}
    btCollisionAlgorithm* CreateCollisionAlgorithm(btCollisionAlgorithmConstructionInfo& ci,
        const btCollisionObjectWrapper* a,const btCollisionObjectWrapper* b) override {
        auto* memory = ci.m_dispatcher1->allocateCollisionAlgorithm(sizeof(FaceTriangleAlgorithm));
        return new(memory) FaceTriangleAlgorithm(ci,a,b,original->m_pdSolver,
            original->m_numPerturbationIterations,original->m_minimumPointsPerturbationThreshold,audit);
    }
};

// The stock compound path drops a child algorithm as soon as exact AABBs stop
// overlapping. A box SAT query also emits no positive-distance witness. Together
// those rules turn a nanometre of separation into a whole unsupported substep.
// Retain a single installed box child's cache over the manifold's normal contact
// range; when SAT has no point, query the unmodified boxes with GJK. The solver
// still sees their real signed distance, including positive separation.
class ContinuousBoxChild final : public btCompoundCollisionAlgorithm {
    btConvexPenetrationDepthSolver* penetration;

    // A single GJK witness can sit at a corner of two parallel faces. Its real
    // lever arm then permits free roll instead of expressing face support.
    // Clip the actual incident box face against the other box's finite face.
    // Box vertex coordinates already include their margins, as in stock SAT.
    static bool faceContacts(const btBoxShape& a,const btTransform& ta,const btBoxShape& b,const btTransform& tb,
        const btVector3& witnessNormal,btScalar threshold,btManifoldResult* result) {
        int reference = 0,incident = 0; btScalar best = 0;
        for (int axis = 0; axis < 3; ++axis) {
            const auto cosine = btFabs(tb.getBasis().getColumn(axis).dot(witnessNormal));
            if (cosine > best) { best = cosine; reference = axis; }
        }
        if (best < .98f) return false;
        auto normal = tb.getBasis().getColumn(reference);
        if (normal.dot(witnessNormal) < 0) normal = -normal;
        best = 0;
        for (int axis = 0; axis < 3; ++axis) {
            const auto cosine = btFabs(ta.getBasis().getColumn(axis).dot(normal));
            if (cosine > best) { best = cosine; incident = axis; }
        }
        if (best < .98f) return false;
        const auto ha = a.getHalfExtentsWithMargin(),hb = b.getHalfExtentsWithMargin();
        const int u = (incident+1)%3,v = (incident+2)%3;
        std::vector<btVector3> polygon;
        for (const auto& signs : {btVector3(-1,-1,0),btVector3(1,-1,0),btVector3(1,1,0),btVector3(-1,1,0)}) {
            btVector3 point(0,0,0);
            point[incident] = ta.getBasis().getColumn(incident).dot(normal) > 0 ? -ha[incident] : ha[incident];
            point[u] = signs.x()*ha[u]; point[v] = signs.y()*ha[v]; polygon.push_back(ta*point);
        }
        for (int axis = 0; axis < 3; ++axis) if (axis != reference) for (int sign : {-1,1}) {
            if (polygon.empty()) return false;
            const auto side = tb.getBasis().getColumn(axis)*btScalar(sign);
            std::vector<btVector3> clipped;
            auto previous = polygon.back(); auto before = hb[axis]-side.dot(previous-tb.getOrigin());
            for (const auto& current : polygon) {
                const auto distance = hb[axis]-side.dot(current-tb.getOrigin());
                if ((before >= 0) != (distance >= 0)) clipped.push_back(previous+(current-previous)*(before/(before-distance)));
                if (distance >= 0) clipped.push_back(current);
                previous = current; before = distance;
            }
            polygon = std::move(clipped);
        }
        bool accepted = false;
        for (const auto& point : polygon) {
            const auto distance = normal.dot(point-tb.getOrigin())-hb[reference];
            if (distance <= threshold) { result->addContactPoint(normal,point-normal*distance,distance); accepted = true; }
        }
        return accepted;
    }
public:
    ContinuousBoxChild(const btCollisionAlgorithmConstructionInfo& ci,const btCollisionObjectWrapper* a,
        const btCollisionObjectWrapper* b,bool swapped,btConvexPenetrationDepthSolver* penetration)
        : btCompoundCollisionAlgorithm(ci,a,b,swapped),penetration(penetration) {}

    void processCollision(const btCollisionObjectWrapper* a,const btCollisionObjectWrapper* b,
        const btDispatcherInfo& info,btManifoldResult* result) override {
        const auto* compoundWrap = m_isSwapped ? b : a;
        const auto* other = m_isSwapped ? a : b;
        const auto* compound = static_cast<const btCompoundShape*>(compoundWrap->getCollisionShape());
        if (compound->getNumChildShapes() != 1 || compound->getChildShape(0)->getShapeType() != BOX_SHAPE_PROXYTYPE
            || other->getCollisionShape()->getShapeType() != BOX_SHAPE_PROXYTYPE) {
            btCompoundCollisionAlgorithm::processCollision(a,b,info,result); return;
        }
        if (compound->getUpdateRevision() != m_compoundShapeRevision) {
            removeChildAlgorithms(); preallocateChildAlgorithms(a,b); m_compoundShapeRevision = compound->getUpdateRevision();
        }
        const auto* child = compound->getChildShape(0);
        const auto transform = compoundWrap->getWorldTransform()*compound->getChildTransform(0);
        const auto threshold = btMin(compound->getContactBreakingThreshold(gContactBreakingThreshold),
            other->getCollisionShape()->getContactBreakingThreshold(gContactBreakingThreshold));
        btVector3 minA,maxA,minB,maxB; child->getAabb(transform,minA,maxA);
        other->getCollisionShape()->getAabb(other->getWorldTransform(),minB,maxB);
        for (int axis = 0; axis < 3; ++axis) if (btMax(minA[axis]-maxB[axis],minB[axis]-maxA[axis]) > threshold) {
            if (m_childCollisionAlgorithms[0]) {
                m_childCollisionAlgorithms[0]->~btCollisionAlgorithm(); m_dispatcher->freeCollisionAlgorithm(m_childCollisionAlgorithms[0]);
                m_childCollisionAlgorithms[0] = nullptr;
            }
            return;
        }
        auto preTransform = compound->getChildTransform(0);
        if (compoundWrap->m_preTransform) preTransform *= *compoundWrap->m_preTransform;
        btCollisionObjectWrapper wrapped(compoundWrap,child,compoundWrap->getCollisionObject(),transform,preTransform,-1,0);
        auto*& algorithm = m_childCollisionAlgorithms[0];
        if (!algorithm) algorithm = m_dispatcher->findAlgorithm(&wrapped,other,m_sharedManifold,BT_CONTACT_POINT_ALGORITHMS);
        const bool first = result->getBody0Internal() == compoundWrap->getCollisionObject();
        const auto* saved = first ? result->getBody0Wrap() : result->getBody1Wrap();
        if (first) { result->setBody0Wrap(&wrapped); result->setShapeIdentifiersA(-1,0); }
        else { result->setBody1Wrap(&wrapped); result->setShapeIdentifiersB(-1,0); }
        algorithm->processCollision(&wrapped,other,info,result);
        btManifoldArray manifolds; algorithm->getAllContactManifolds(manifolds);
        if (manifolds.size() == 1 && manifolds[0]->getNumContacts() == 0) {
            btVoronoiSimplexSolver simplex;
            const auto* box = static_cast<const btConvexShape*>(child);
            const auto* floor = static_cast<const btConvexShape*>(other->getCollisionShape());
            btGjkPairDetector detector(box,floor,&simplex,penetration);
            btGjkPairDetector::ClosestPointInput input;
            input.m_transformA = transform; input.m_transformB = other->getWorldTransform();
            const auto range = box->getMargin()+floor->getMargin()+manifolds[0]->getContactBreakingThreshold();
            input.m_maximumDistanceSquared = range*range;
            btPointCollector witness; detector.getClosestPoints(input,witness,info.m_debugDraw);
            if (witness.m_hasResult && witness.m_distance <= manifolds[0]->getContactBreakingThreshold()) {
                result->setPersistentManifold(manifolds[0]);
                if (!faceContacts(*static_cast<const btBoxShape*>(box),transform,*static_cast<const btBoxShape*>(floor),
                    other->getWorldTransform(),witness.m_normalOnBInWorld,manifolds[0]->getContactBreakingThreshold(),result))
                    result->addContactPoint(witness.m_normalOnBInWorld,witness.m_pointInWorld,witness.m_distance);
                result->refreshContactPoints();
            }
        }
        if (first) result->setBody0Wrap(saved); else result->setBody1Wrap(saved);
    }
};

struct ContinuousBoxChildFactory final : btCollisionAlgorithmCreateFunc {
    bool swapped; btConvexPenetrationDepthSolver* penetration;
    ContinuousBoxChildFactory(bool swapped,btConvexPenetrationDepthSolver* penetration) : swapped(swapped),penetration(penetration) {}
    btCollisionAlgorithm* CreateCollisionAlgorithm(btCollisionAlgorithmConstructionInfo& ci,
        const btCollisionObjectWrapper* a,const btCollisionObjectWrapper* b) override {
        auto* memory = ci.m_dispatcher1->allocateCollisionAlgorithm(sizeof(ContinuousBoxChild));
        return new(memory) ContinuousBoxChild(ci,a,b,swapped,penetration);
    }
};

struct Session {
    btDiscreteDynamicsWorld* world;
    btConstraintSolver* original;
    RowSolver solver;
    btConvexConvexAlgorithm::CreateFunc* contactFactory;
    int perturbations,minimumContactPoints;
    bool satConvex;
    std::unique_ptr<FaceTriangleFactory> faceFactory;
    btCollisionAlgorithmCreateFunc* originalCompoundBox;
    btCollisionAlgorithmCreateFunc* originalBoxCompound;
    std::unique_ptr<ContinuousBoxChildFactory> compoundBox,boxCompound;
};
std::mutex sessionMutex;
std::unordered_map<btDiscreteDynamicsWorld*,Session*> sessions;
void invalid(JNIEnv* env, const char* message) { env->ThrowNew(env->FindClass("java/lang/IllegalArgumentException"), message); }
}

extern "C" JNIEXPORT jlong JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MultiBodyRows_install(
    JNIEnv* env, jclass, jlong space, jlongArray bodyIds) {
    if (!space || !bodyIds || env->GetArrayLength(bodyIds) < 2) { invalid(env, "World and at least two participants required"); return 0; }
    auto* world = reinterpret_cast<jmePhysicsSpace*>(space)->getDynamicsWorld();
    std::lock_guard<std::mutex> lock(sessionMutex);
    if (sessions.count(world)) { invalid(env,"This world already owns a native row session"); return 0; }
    if (world->getWorldType() != BT_SOFT_RIGID_DYNAMICS_WORLD) {
        invalid(env, "Experimental rows require a PhysicsSoftSpace, not the multithreaded island solver pool"); return 0;
    }
    std::vector<jlong> ids(env->GetArrayLength(bodyIds));
    env->GetLongArrayRegion(bodyIds, 0, ids.size(), ids.data());
    auto session = std::make_unique<Session>();
    session->world = world; session->original = world->getConstraintSolver();
    auto* dispatcher = static_cast<btCollisionDispatcher*>(world->getDispatcher());
    session->contactFactory = static_cast<btConvexConvexAlgorithm::CreateFunc*>(dispatcher
        ->getCollisionConfiguration()->getCollisionAlgorithmCreateFunc(CONVEX_HULL_SHAPE_PROXYTYPE,TRIANGLE_SHAPE_PROXYTYPE));
    session->perturbations = session->contactFactory->m_numPerturbationIterations;
    session->minimumContactPoints = session->contactFactory->m_minimumPointsPerturbationThreshold;
    session->satConvex = world->getDispatchInfo().m_enableSatConvex;
    for (auto id : ids) {
        auto* body = reinterpret_cast<btRigidBody*>(id);
        bool found = false;
        for (int i = 0; i < world->getNumCollisionObjects(); ++i) found |= world->getCollisionObjectArray()[i] == body;
        if (!id || !found || !body->getInvMass() || body->isKinematicObject()
            || (body->getLinearFactor() - btVector3(1,1,1)).length2() != 0
            || (body->getAngularFactor() - btVector3(1,1,1)).length2() != 0
            || std::find(session->solver.participants.begin(), session->solver.participants.end(), body) != session->solver.participants.end()) {
            invalid(env, "Distinct live dynamic participants with unit factors required"); return 0;
        }
        session->solver.participants.push_back(body);
    }
    session->originalCompoundBox = dispatcher->getCollisionConfiguration()->getCollisionAlgorithmCreateFunc(COMPOUND_SHAPE_PROXYTYPE,BOX_SHAPE_PROXYTYPE);
    session->originalBoxCompound = dispatcher->getCollisionConfiguration()->getCollisionAlgorithmCreateFunc(BOX_SHAPE_PROXYTYPE,COMPOUND_SHAPE_PROXYTYPE);
    session->compoundBox = std::make_unique<ContinuousBoxChildFactory>(false,session->contactFactory->m_pdSolver);
    session->boxCompound = std::make_unique<ContinuousBoxChildFactory>(true,session->contactFactory->m_pdSolver);
    dispatcher->registerCollisionCreateFunc(COMPOUND_SHAPE_PROXYTYPE,BOX_SHAPE_PROXYTYPE,session->compoundBox.get());
    dispatcher->registerCollisionCreateFunc(BOX_SHAPE_PROXYTYPE,COMPOUND_SHAPE_PROXYTYPE,session->boxCompound.get());
    world->setConstraintSolver(&session->solver);
    sessions[world] = session.get();
    return reinterpret_cast<jlong>(session.release());
}

extern "C" JNIEXPORT jlong JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MultiBodyRows_createIslandLink(
    JNIEnv* env, jclass, jlong a, jlong b) {
    if (!a || !b || a == b) { invalid(env, "Distinct bodies required"); return 0; }
    return reinterpret_cast<jlong>(new IslandLink(*reinterpret_cast<btRigidBody*>(a), *reinterpret_cast<btRigidBody*>(b)));
}

extern "C" JNIEXPORT jfloatArray JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MultiBodyRows_readSurfaceVelocity(
    JNIEnv* env,jclass,jlong id,jint participant,jfloat x,jfloat y,jfloat z) {
    if (!id || !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
        invalid(env,"Live session and finite surface point required"); return nullptr;
    }
    auto& solver = reinterpret_cast<Session*>(id)->solver;
    if (participant < 0 || participant >= int(solver.participants.size())) {
        invalid(env,"Session-local surface participant required"); return nullptr;
    }
    btVector3 velocity;
    if (!solver.surfaceVelocity(participant,{x,y,z},velocity)) { invalid(env,"Surface velocity left its installed chart"); return nullptr; }
    const jfloat values[]{velocity.x(),velocity.y(),velocity.z()};
    auto result = env->NewFloatArray(3);
    env->SetFloatArrayRegion(result,0,3,values);
    return result;
}

namespace {
// Query the installed collision union. EmptyShape has no surface even though
// its material body retains finite mass and inertia.
bool pointSeparation(const btCollisionShape& shape,const btTransform& transform,
    const btVector3& point,btScalar radius,btScalar& separation) {
    if (shape.getShapeType() == EMPTY_SHAPE_PROXYTYPE) {
        separation = std::numeric_limits<btScalar>::infinity(); return true;
    }
    if (shape.isCompound()) {
        const auto& compound = static_cast<const btCompoundShape&>(shape);
        separation = std::numeric_limits<btScalar>::infinity();
        for (int i = 0; i < compound.getNumChildShapes(); ++i) {
            btScalar child;
            if (!pointSeparation(*compound.getChildShape(i),transform*compound.getChildTransform(i),point,radius,child)) return false;
            separation = btMin(separation,child);
        }
        return true;
    }
    if (!shape.isConvex()) return false;
    if (shape.getShapeType() == CONVEX_HULL_SHAPE_PROXYTYPE) {
        const auto& hull = static_cast<const btConvexHullShape&>(shape);
        const auto* poly = hull.getConvexPolyhedron();
        bool preserved = poly && poly->m_vertices.size() == hull.getNumPoints();
        if (preserved) for (int i = 0; i < hull.getNumPoints(); ++i)
            if (poly->m_vertices[i] != hull.getUnscaledPoints()[i]) { preserved = false; break; }
        // Bullet-created features may already be scaled or reordered. Only the
        // exact retained unscaled material vertices have this face-plane chart.
        if (preserved && poly->m_faces.size()) {
            const auto p = transform.invXform(point),scale = hull.getLocalScaling();
            double maximum = -std::numeric_limits<double>::infinity();
            double distance2 = std::numeric_limits<double>::infinity();
            for (int faceIndex = 0; faceIndex < poly->m_faces.size(); ++faceIndex) {
                const auto& face = poly->m_faces[faceIndex];
                if (face.m_indices.size() < 3) return false;
                btVector3 n(face.m_plane[0]/scale.x(),face.m_plane[1]/scale.y(),face.m_plane[2]/scale.z());
                const auto magnitude = n.length();
                if (!(magnitude > 0) || !std::isfinite(magnitude)) return false;
                n /= magnitude;
                const auto signedDistance = n.dot(p)+face.m_plane[3]/magnitude;
                maximum = std::max(maximum,double(signedDistance));
                const auto projection = p-n*signedDistance;
                bool onFace = true;
                for (int edge = 0; edge < face.m_indices.size(); ++edge) {
                    const auto a = poly->m_vertices[face.m_indices[edge]]*scale;
                    const auto b = poly->m_vertices[face.m_indices[(edge+1)%face.m_indices.size()]]*scale;
                    const auto ab = b-a;
                    if (ab.cross(projection-a).dot(n) < -1e-8f) onFace = false;
                    const auto length2 = ab.length2();
                    const auto fraction = length2 > 0 ? btClamped((p-a).dot(ab)/length2,btScalar(0),btScalar(1)) : btScalar(0);
                    distance2 = std::min(distance2,double((p-a-ab*fraction).length2()));
                }
                if (onFace) distance2 = std::min(distance2,double(signedDistance)*signedDistance);
            }
            // EPA's absolute tolerance can invert the sign inside a sub-mm
            // hull. Its preserved face planes give the exact interior depth;
            // outside, use actual face projections and edges, including the
            // rounded collision margin once. No convex hull is rebuilt here.
            separation = (maximum <= 0 ? maximum : std::sqrt(distance2))-hull.getMargin()-radius;
            return std::isfinite(separation);
        }
    }
    btGjkEpaSolver2::sResults result;
    separation = btGjkEpaSolver2::SignedDistance(point,radius,static_cast<const btConvexShape*>(&shape),transform,result);
    return std::isfinite(separation) && separation < SIMD_INFINITY;
}
}

extern "C" JNIEXPORT jfloat JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MultiBodyRows_readPointSeparation(
    JNIEnv* env,jclass,jlong id,jint participant,jfloat x,jfloat y,jfloat z,jfloat radius) {
    if (!id || !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)
        || !std::isfinite(radius) || radius < 0) {
        invalid(env,"Live session, finite point and nonnegative radius required"); return 0;
    }
    auto& solver = reinterpret_cast<Session*>(id)->solver;
    if (participant < 0 || size_t(participant) >= solver.participants.size()) {
        invalid(env,"Session-local surface participant required"); return 0;
    }
    const auto& body = *solver.participants[participant]; btScalar separation;
    if (!pointSeparation(*body.getCollisionShape(),body.getWorldTransform(),{x,y,z},radius,separation)) {
        invalid(env,"Installed convex point-separation query failed"); return 0;
    }
    return separation;
}

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MultiBodyRows_equalityBlock(
    JNIEnv* env, jclass, jlong id, jboolean enabled) {
    if (!id) { invalid(env, "Live session required"); return; }
    reinterpret_cast<Session*>(id)->solver.equalityBlock = enabled;
}

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MultiBodyRows_coupledFriction(
    JNIEnv* env,jclass,jlong id,jboolean enabled) {
    if (!id) { invalid(env,"Live session required"); return; }
    reinterpret_cast<Session*>(id)->solver.coupledFriction = enabled;
}

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MultiBodyRows_projectContacts(
    JNIEnv* env, jclass, jlong id, jboolean enabled) {
    if (!id) { invalid(env, "Live session required"); return; }
    reinterpret_cast<Session*>(id)->solver.contactProjection = enabled;
}

#ifndef SPARK_RUNTIME_ROWS
extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MultiBodyRows_constrainedRecovery(
    JNIEnv* env,jclass,jlong id,jboolean enabled) {
    if (!id) { invalid(env,"Live session required"); return; }
    reinterpret_cast<Session*>(id)->solver.constrainedRecovery = enabled;
}
#endif

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MultiBodyRows_projectBoundedRows(
    JNIEnv* env, jclass, jlong id, jboolean enabled) {
    if (!id) { invalid(env, "Live session required"); return; }
    auto& solver = reinterpret_cast<Session*>(id)->solver;
    solver.boundedProjection = enabled;
    solver.cachedSparseOrder.clear();
}

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MultiBodyRows_multipointContacts(
    JNIEnv* env,jclass,jlong id,jboolean enabled) {
    if (!id) { invalid(env,"Live session required"); return; }
    auto& session = *reinterpret_cast<Session*>(id);
    session.contactFactory->m_numPerturbationIterations = enabled ? 3 : session.perturbations;
    session.contactFactory->m_minimumPointsPerturbationThreshold = enabled ? 3 : session.minimumContactPoints;
}

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MultiBodyRows_faceContacts(
    JNIEnv* env,jclass,jlong id,jboolean enabled) {
    if (!id) { invalid(env,"Live session required"); return; }
    auto& session = *reinterpret_cast<Session*>(id);
    session.world->getDispatchInfo().m_enableSatConvex = enabled ? true : session.satConvex;
}

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MultiBodyRows_marginFaceContacts(
    JNIEnv* env,jclass,jlong id,jboolean enabled) {
    if (!id) { invalid(env,"Live session required"); return; }
    auto& session = *reinterpret_cast<Session*>(id);
    if (!session.faceFactory) session.faceFactory = std::make_unique<FaceTriangleFactory>(session.contactFactory,session.solver);
    static_cast<btCollisionDispatcher*>(session.world->getDispatcher())->registerCollisionCreateFunc(
        CONVEX_HULL_SHAPE_PROXYTYPE,TRIANGLE_SHAPE_PROXYTYPE,enabled
            ? static_cast<btCollisionAlgorithmCreateFunc*>(session.faceFactory.get()) : session.contactFactory);
}

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MultiBodyRows_extensibleContacts(
    JNIEnv* env, jclass, jlong id, jfloatArray geometry) {
    if (!id || !geometry) { invalid(env,"Live session and extension geometry required"); return; }
    auto& solver = reinterpret_cast<Session*>(id)->solver;
    const int size = env->GetArrayLength(geometry);
    if (size != 0 && size != int(solver.participants.size()*11)) {
        invalid(env,"Eleven extension components per participant required"); return;
    }
    std::vector<jfloat> values(size);
    env->GetFloatArrayRegion(geometry,0,size,values.data());
    for (auto value : values) if (!std::isfinite(value)) { invalid(env,"Finite extension geometry required"); return; }
    std::vector<Extension> extensions;
    for (int i = 0; i < size; i += 11) {
        Extension extension{{values[i],values[i+1],values[i+2]}, {values[i+3],values[i+4],values[i+5]},
            {values[i+6],values[i+7],values[i+8]},values[i+9],values[i+10] != 0};
        if (!solver.stationNormals.empty()) extension.stationNormal = solver.stationNormals[i/11];
        extension.outerNormal = solver.outerNormals.empty() ? extension.stationNormal : solver.outerNormals[i/11];
        if (!solver.sectionHalfExtents.empty()) {
            extension.halfWidth = solver.sectionHalfExtents[i/11].x();
            extension.halfThickness = solver.sectionHalfExtents[i/11].y();
        }
        if (extension.length != 0 && (btFabs(extension.axis.length2()-1) > 1e-4
            || btFabs(extension.normal.length2()-1) > 1e-4 || btFabs(extension.axis.dot(extension.normal)) > 1e-4
            || !insideEndpointChart(*solver.participants[i/11],extension,extension.stationNormal)
            || !insideEndpointChart(*solver.participants[i/11],extension,extension.outerNormal))) {
            invalid(env,"Orthonormal surface inside the longitudinal chart required"); return;
        }
        extensions.push_back(extension);
    }
    solver.extensions = std::move(extensions);
}

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MultiBodyRows_sectionHalfExtents(
    JNIEnv* env,jclass,jlong id,jfloatArray extents) {
    if (!id || !extents) { invalid(env,"Live session and material sections required"); return; }
    auto& solver = reinterpret_cast<Session*>(id)->solver;
    const auto count = solver.participants.size();
    if (env->GetArrayLength(extents) != int(count*2)) { invalid(env,"Width and thickness half extents per participant required"); return; }
    std::vector<jfloat> values(count*2); env->GetFloatArrayRegion(extents,0,count*2,values.data());
    std::vector<btVector3> sections;
    for (size_t body = 0; body < count; ++body) {
        const auto width = values[body*2],thickness = values[body*2+1];
        if (!std::isfinite(width) || !std::isfinite(thickness) || width <= 0 || thickness <= 0) {
            invalid(env,"Finite positive material section dimensions required"); return;
        }
        sections.emplace_back(width,thickness,0);
    }
    solver.sectionHalfExtents = std::move(sections);
    for (size_t body = 0; body < solver.extensions.size(); ++body) {
        solver.extensions[body].halfWidth = solver.sectionHalfExtents[body].x();
        solver.extensions[body].halfThickness = solver.sectionHalfExtents[body].y();
    }
}

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MultiBodyRows_stationNormals(
    JNIEnv* env,jclass,jlong id,jfloatArray normals) {
    if (!id || !normals) { invalid(env,"Live session and station plane normals required"); return; }
    auto& solver = reinterpret_cast<Session*>(id)->solver;
    const auto count = solver.participants.size();
    if (env->GetArrayLength(normals) != int(count*3)) { invalid(env,"Three plane-normal components per participant required"); return; }
    std::vector<jfloat> values(count*3); env->GetFloatArrayRegion(normals,0,count*3,values.data());
    std::vector<btVector3> planes;
    for (size_t i = 0; i < count; ++i) {
        const btVector3 normal(values[i*3],values[i*3+1],values[i*3+2]);
        if (!std::isfinite(normal.length2()) || btFabs(normal.length2()-1) > 1e-4) {
            invalid(env,"Finite unit station plane normals required"); return;
        }
        if (!solver.extensions.empty() && solver.extensions[i].length != 0
            && !insideEndpointChart(*solver.participants[i],solver.extensions[i],normal)) {
            invalid(env,"Installed surface outside its station chart"); return;
        }
        planes.push_back(normal);
    }
    solver.stationNormals = planes;
    for (size_t i = 0; i < solver.extensions.size(); ++i) {
        solver.extensions[i].stationNormal = planes[i];
        if (solver.outerNormals.empty()) solver.extensions[i].outerNormal = planes[i];
    }
}

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MultiBodyRows_outerNormals(
    JNIEnv* env,jclass,jlong id,jfloatArray normals) {
    if (!id || !normals) { invalid(env,"Live session and outer endpoint plane normals required"); return; }
    auto& solver = reinterpret_cast<Session*>(id)->solver;
    const auto count = solver.participants.size();
    const int size = env->GetArrayLength(normals);
    if (size != 0 && size != int(count*3)) { invalid(env,"Three outer-plane components per participant or empty defaults required"); return; }
    std::vector<jfloat> values(size); env->GetFloatArrayRegion(normals,0,size,values.data());
    std::vector<btVector3> planes;
    for (int i = 0; i < size; i += 3) {
        btVector3 normal(values[i],values[i+1],values[i+2]);
        if (!std::isfinite(normal.length2()) || btFabs(normal.length2()-1) > 1e-4) {
            invalid(env,"Finite unit outer endpoint plane normals required"); return;
        }
        if (!solver.extensions.empty() && solver.extensions[i/3].length != 0
            && !insideEndpointChart(*solver.participants[i/3],solver.extensions[i/3],normal)) {
            invalid(env,"Installed surface outside its outer endpoint chart"); return;
        }
        planes.push_back(normal);
    }
    solver.outerNormals = std::move(planes);
    for (size_t i = 0; i < solver.extensions.size(); ++i)
        solver.extensions[i].outerNormal = solver.outerNormals.empty() ? solver.extensions[i].stationNormal : solver.outerNormals[i];
}

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MultiBodyRows_outerFrames(
    JNIEnv* env,jclass,jlong id,jintArray sources,jfloatArray localNormals) {
    if (!id || !sources || !localNormals) { invalid(env,"Live session and outer frame sources required"); return; }
    auto& solver = reinterpret_cast<Session*>(id)->solver;
    const auto count = solver.participants.size();
    if (env->GetArrayLength(sources) != int(count) || env->GetArrayLength(localNormals) != int(count*3)) {
        invalid(env,"One source and local normal per participant required"); return;
    }
    std::vector<jint> ids(count); std::vector<jfloat> values(count*3);
    env->GetIntArrayRegion(sources,0,count,ids.data()); env->GetFloatArrayRegion(localNormals,0,count*3,values.data());
    std::vector<btVector3> normals;
    for (size_t i = 0; i < count; ++i) {
        btVector3 normal(values[i*3],values[i*3+1],values[i*3+2]);
        if (ids[i] < -1 || ids[i] >= int(count) || !std::isfinite(normal.length2())
            || (ids[i] >= 0 && btFabs(normal.length2()-1) > 1e-4)) {
            invalid(env,"Valid outer-frame source and finite unit local normal required"); return;
        }
        normals.push_back(normal);
    }
    solver.outerFrameSources.assign(ids.begin(),ids.end()); solver.outerFrameNormals = std::move(normals);
}

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MultiBodyRows_movingStations(
    JNIEnv* env,jclass,jlong id,jintArray sources,jfloatArray pivots) {
    if (!id || !sources || !pivots) { invalid(env,"Live session and station source maps required"); return; }
    auto& solver = reinterpret_cast<Session*>(id)->solver;
    const auto count = solver.participants.size();
    if (env->GetArrayLength(sources) != int(count) || env->GetArrayLength(pivots) != int(count*3)) {
        invalid(env,"One station source index and local pivot per participant required"); return;
    }
    std::vector<jint> ids(count); std::vector<jfloat> values(count*3);
    env->GetIntArrayRegion(sources,0,count,ids.data()); env->GetFloatArrayRegion(pivots,0,count*3,values.data());
    for (size_t i = 0; i < count; ++i) if (ids[i] < -1 || ids[i] >= int(count) || ids[i] == int(i)) {
        invalid(env,"A station source must be another participant or -1 for a static station"); return;
    }
    for (auto value : values) if (!std::isfinite(value)) { invalid(env,"Finite station pivots required"); return; }
    solver.stationSources.assign(ids.begin(),ids.end()); solver.stationPivots.clear();
    for (size_t i = 0; i < count; ++i) solver.stationPivots.push_back({values[i*3],values[i*3+1],values[i*3+2]});
}

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MultiBodyRows_stationFrames(
    JNIEnv* env,jclass,jlong id,jintArray sources,jfloatArray localNormals,jfloatArray localPivots) {
    if (!id || !sources || !localNormals || !localPivots) { invalid(env,"Live session and station frame maps required"); return; }
    auto& solver = reinterpret_cast<Session*>(id)->solver;
    const auto count = solver.participants.size();
    if (env->GetArrayLength(sources) != int(count) || env->GetArrayLength(localNormals) != int(count*3)
        || env->GetArrayLength(localPivots) != int(count*3)) {
        invalid(env,"One source, local normal and orientation pivot per participant required"); return;
    }
    std::vector<jint> ids(count); std::vector<jfloat> normals(count*3),pivots(count*3);
    env->GetIntArrayRegion(sources,0,count,ids.data());
    env->GetFloatArrayRegion(localNormals,0,count*3,normals.data()); env->GetFloatArrayRegion(localPivots,0,count*3,pivots.data());
    std::vector<btVector3> parsedNormals,parsedPivots;
    for (size_t i = 0; i < count; ++i) {
        const btVector3 normal(normals[i*3],normals[i*3+1],normals[i*3+2]);
        const btVector3 pivot(pivots[i*3],pivots[i*3+1],pivots[i*3+2]);
        if (ids[i] < -1 || ids[i] >= int(count) || !std::isfinite(normal.length2()) || !std::isfinite(pivot.length2())
            || (ids[i] >= 0 && btFabs(normal.length2()-1) > 1e-4)) {
            invalid(env,"Valid station frame, finite pivot and unit local normal required"); return;
        }
        parsedNormals.push_back(normal); parsedPivots.push_back(pivot);
    }
    solver.stationFrameSources.assign(ids.begin(),ids.end());
    solver.stationFrameNormals = std::move(parsedNormals); solver.stationFramePivots = std::move(parsedPivots);
}

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MultiBodyRows_intervalCaps(
    JNIEnv* env,jclass,jlong id,jintArray sources,jfloatArray pivots,jintArray frames,jfloatArray normals) {
    if (!id || !sources || !pivots || !frames || !normals) { invalid(env,"Live session and interval cap maps required"); return; }
    auto& solver = reinterpret_cast<Session*>(id)->solver;
    const auto count = solver.participants.size();
    if (env->GetArrayLength(sources) != int(count) || env->GetArrayLength(frames) != int(count)
        || env->GetArrayLength(pivots) != int(count*3) || env->GetArrayLength(normals) != int(count*3)) {
        invalid(env,"One point source, normal source, pivot and normal per participant required"); return;
    }
    std::vector<jint> ids(count),frameIds(count); std::vector<jfloat> points(count*3),directions(count*3);
    env->GetIntArrayRegion(sources,0,count,ids.data()); env->GetIntArrayRegion(frames,0,count,frameIds.data());
    env->GetFloatArrayRegion(pivots,0,count*3,points.data()); env->GetFloatArrayRegion(normals,0,count*3,directions.data());
    std::vector<IntervalCap> caps;
    for (size_t i = 0; i < count; ++i) {
        IntervalCap cap; cap.source = ids[i]; cap.frame = frameIds[i];
        cap.pivot = {points[i*3],points[i*3+1],points[i*3+2]}; cap.normal = {directions[i*3],directions[i*3+1],directions[i*3+2]};
        if (cap.source < -1 || cap.source >= int(count) || cap.frame < -1 || cap.frame >= int(count)
            || !std::isfinite(cap.pivot.length2()) || !std::isfinite(cap.normal.length2())
            || (cap.source >= 0 && btFabs(cap.normal.length2()-1) > 1e-4)) {
            invalid(env,"Finite cap maps with valid point/normal sources required"); return;
        }
        caps.push_back(cap);
    }
    solver.intervalCaps = std::move(caps);
}

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MultiBodyRows_sharedCutNormals(
    JNIEnv* env,jclass,jlong id,jintArray previous,jfloatArray previousAxes,jintArray next,jfloatArray nextAxes) {
    if (!id || !previous || !previousAxes || !next || !nextAxes) { invalid(env,"Live session and shared cut sources required"); return; }
    auto& solver = reinterpret_cast<Session*>(id)->solver;
    const auto count = solver.participants.size()*3;
    if (env->GetArrayLength(previous) != int(count) || env->GetArrayLength(next) != int(count)
        || env->GetArrayLength(previousAxes) != int(count*3) || env->GetArrayLength(nextAxes) != int(count*3)) {
        invalid(env,"Three cuts per body, each with two sources and their local surface axes required"); return;
    }
    std::vector<jint> aIds(count),bIds(count); std::vector<jfloat> aAxes(count*3),bAxes(count*3);
    env->GetIntArrayRegion(previous,0,count,aIds.data()); env->GetIntArrayRegion(next,0,count,bIds.data());
    env->GetFloatArrayRegion(previousAxes,0,count*3,aAxes.data()); env->GetFloatArrayRegion(nextAxes,0,count*3,bAxes.data());
    std::vector<SharedCut> cuts;
    for (size_t i = 0; i < count; ++i) {
        SharedCut cut; cut.previous = aIds[i]; cut.next = bIds[i];
        cut.previousAxis = {aAxes[i*3],aAxes[i*3+1],aAxes[i*3+2]}; cut.nextAxis = {bAxes[i*3],bAxes[i*3+1],bAxes[i*3+2]};
        if (cut.previous < -1 || cut.previous >= int(solver.participants.size()) || cut.next < -1
            || cut.next >= int(solver.participants.size()) || (cut.previous < 0) != (cut.next < 0)
            || !std::isfinite(cut.previousAxis.length2()) || !std::isfinite(cut.nextAxis.length2())
            || (cut.previous >= 0 && (btFabs(cut.previousAxis.length2()-1) > 1e-4 || btFabs(cut.nextAxis.length2()-1) > 1e-4))) {
            invalid(env,"Valid shared cut sources and unit installed surface axes required"); return;
        }
        if (cut.previous >= 0) {
            const auto a = solver.participants[cut.previous]->getWorldTransform().getBasis()*cut.previousAxis;
            const auto b = solver.participants[cut.next]->getWorldTransform().getBasis()*cut.nextAxis;
            if ((a+b).length2() < 1e-6f) { invalid(env,"Opposing surfaces have no shared cut chart"); return; }
        }
        cuts.push_back(cut);
    }
    solver.sharedCuts = std::move(cuts);
}

extern "C" JNIEXPORT jfloatArray JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MultiBodyRows_inspectExtension(
    JNIEnv* env,jclass,jlong id,jfloatArray state) {
    const auto size = state ? env->GetArrayLength(state) : 0;
    if (!id || (size != 17 && size != 20 && size != 23 && size != 26 && size != 32 && size != 34)) { invalid(env,"Body and17-component geometry with optional plane normals, frame point, interval cap and section dimensions required"); return nullptr; }
    jfloat v[34]{}; env->GetFloatArrayRegion(state,0,size,v);
    for (auto value : v) if (!std::isfinite(value)) { invalid(env,"Finite geometry required"); return nullptr; }
    const auto& body = *reinterpret_cast<btRigidBody*>(id);
    Extension extension{{v[0],v[1],v[2]},{v[3],v[4],v[5]},{v[6],v[7],v[8]},v[9],v[10] != 0};
    if (size >= 20) extension.stationNormal = {v[17],v[18],v[19]};
    extension.outerNormal = size >= 23 ? btVector3(v[20],v[21],v[22]) : extension.stationNormal;
    if (size >= 32) {
        extension.capped = true; extension.capPoint = {v[26],v[27],v[28]}; extension.capNormal = {v[29],v[30],v[31]};
        if (btFabs(extension.capNormal.length2()-1) > 1e-4
            || !insideEndpointChart(body,extension,extension.capNormal)) {
            invalid(env,"Cap outside longitudinal chart"); return nullptr;
        }
    }
    if (size == 34) {
        if (v[32] <= 0 || v[33] <= 0) { invalid(env,"Finite positive section dimensions required"); return nullptr; }
        extension.halfWidth = v[32]; extension.halfThickness = v[33];
    }
    if (btFabs(extension.stationNormal.length2()-1) > 1e-4
        || btFabs(extension.outerNormal.length2()-1) > 1e-4
        || (extension.length != 0 && (!insideEndpointChart(body,extension,extension.stationNormal)
            || !insideEndpointChart(body,extension,extension.outerNormal)))) {
        invalid(env,"Surface outside longitudinal chart"); return nullptr;
    }
    const auto map = surfaceMap(body,extension,{v[11],v[12],v[13]},{v[14],v[15],v[16]},{v[23],v[24],v[25]});
    const auto& term = map.body; const auto& torque = map.outerTorque; const auto& foldTorque = map.foldTorque;
    const jfloat out[]{term.linear.x(),term.linear.y(),term.linear.z(),term.angular.x(),term.angular.y(),term.angular.z(),
        map.foldSensitivity,torque.x(),torque.y(),torque.z(),foldTorque.x(),foldTorque.y(),foldTorque.z(),
        map.capSensitivity,map.capTorque.x(),map.capTorque.y(),map.capTorque.z()};
    const int resultSize = size >= 32 ? 17 : size == 26 ? 13 : size == 23 ? 10 : 7;
    auto result = env->NewFloatArray(resultSize);
    if (result) env->SetFloatArrayRegion(result,0,resultSize,out);
    return result;
}

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MultiBodyRows_exactHullVertices(
    JNIEnv* env,jclass,jlong id,jfloatArray vertices) {
    if (!id || !vertices || env->GetArrayLength(vertices) != 24) { invalid(env,"Fresh eight-vertex hull required"); return; }
    auto* shape = reinterpret_cast<btCollisionShape*>(id);
    if (shape->getShapeType() != CONVEX_HULL_SHAPE_PROXYTYPE) { invalid(env,"Convex hull required"); return; }
    auto& hull = *static_cast<btConvexHullShape*>(shape);
    if (hull.getNumPoints() != 8 || hull.getConvexPolyhedron()) {
        invalid(env,"Only a fresh, uninstalled eight-vertex hull is supported"); return;
    }
    jfloat v[24]; env->GetFloatArrayRegion(vertices,0,24,v);
    for (auto value : v) if (!std::isfinite(value)) { invalid(env,"Finite hull vertices required"); return; }
    // The stock constructor's optimizeConvexHull quantizes all coordinates to
    // a 10216-cell grid. These are already the eight convex extreme vertices;
    // preserve that specified surface before installing it on any rigid body.
    for (int i = 0; i < 8; ++i) hull.getUnscaledPoints()[i].setValue(v[i*3],v[i*3+1],v[i*3+2]);
    hull.recalcLocalAabb();
    // Construct the known convex prism's six real faces without another hull
    // quantization. This is used only when this test world opts into SAT
    // hull/triangle clipping; the support vertices stay exactly the same.
    btConvexPolyhedron polyhedron;
    for (int i = 0; i < 8; ++i) polyhedron.m_vertices.push_back(hull.getUnscaledPoints()[i]);
    const int faces[][4]{{0,1,3,2},{4,6,7,5},{0,4,5,1},{2,3,7,6},{0,2,6,4},{1,5,7,3}};
    for (const auto& indices : faces) {
        btFace face;
        const auto& a = polyhedron.m_vertices[indices[0]];
        const auto normal = (polyhedron.m_vertices[indices[1]]-a).cross(polyhedron.m_vertices[indices[2]]-a).normalized();
        for (auto index : indices) face.m_indices.push_back(index);
        for (int axis = 0; axis < 3; ++axis) face.m_plane[axis] = normal[axis];
        face.m_plane[3] = -normal.dot(a);
        polyhedron.m_faces.push_back(face);
    }
    polyhedron.m_uniqueEdges.push_back((polyhedron.m_vertices[4]-polyhedron.m_vertices[0]).normalized());
    polyhedron.m_uniqueEdges.push_back((polyhedron.m_vertices[2]-polyhedron.m_vertices[0]).normalized());
    polyhedron.m_uniqueEdges.push_back((polyhedron.m_vertices[1]-polyhedron.m_vertices[0]).normalized());
    polyhedron.m_uniqueEdges.push_back((polyhedron.m_vertices[5]-polyhedron.m_vertices[1]).normalized());
    polyhedron.m_uniqueEdges.push_back((polyhedron.m_vertices[3]-polyhedron.m_vertices[1]).normalized());
    polyhedron.initialize2();
    hull.setPolyhedralFeatures(polyhedron);
}

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MultiBodyRows_exactClippedHullVertices(
    JNIEnv* env,jclass,jlong id,jfloatArray vertices) {
    const int size = vertices ? env->GetArrayLength(vertices) : 0;
    if (!id || size < 12 || size > 36 || size%3) { invalid(env,"Fresh clipped convex plate with4-12 vertices required"); return; }
    auto* shape = reinterpret_cast<btCollisionShape*>(id);
    if (shape->getShapeType() != CONVEX_HULL_SHAPE_PROXYTYPE) { invalid(env,"Convex hull required"); return; }
    auto& hull = *static_cast<btConvexHullShape*>(shape);
    if (hull.getConvexPolyhedron() || hull.getNumPoints() > size/3) { invalid(env,"Fresh uninstalled clipped hull required"); return; }
    std::vector<jfloat> values(size); env->GetFloatArrayRegion(vertices,0,size,values.data());
    for (auto value : values) if (!std::isfinite(value)) { invalid(env,"Finite clipped vertices required"); return; }
    while (hull.getNumPoints() < size/3) hull.addPoint({0,0,0},false);
    btConvexPolyhedron polyhedron;
    for (int i = 0; i < size/3; ++i) {
        hull.getUnscaledPoints()[i].setValue(values[i*3],values[i*3+1],values[i*3+2]);
        polyhedron.m_vertices.push_back(hull.getUnscaledPoints()[i]);
    }
    hull.recalcLocalAabb();
    // Build each actual supporting plane once; sort its vertices around the
    // outward normal. This is geometry on the single clipped convex plate,
    // not collision subdivision or quantized convex-hull reconstruction.
    for (int a = 0; a < size/3; ++a) for (int b = a+1; b < size/3; ++b) for (int c = b+1; c < size/3; ++c) {
        const auto& origin = polyhedron.m_vertices[a];
        auto normal = (polyhedron.m_vertices[b]-origin).cross(polyhedron.m_vertices[c]-origin);
        if (normal.length2() < 1e-16f) continue;
        normal.normalize();
        btScalar lo = 0,hi = 0;
        for (int i = 0; i < size/3; ++i) {
            const auto distance = normal.dot(polyhedron.m_vertices[i]-origin);
            lo = btMin(lo,distance); hi = btMax(hi,distance);
        }
        if (lo < -1e-6f && hi > 1e-6f) continue;
        if (hi > 1e-6f) normal = -normal;
        const auto distance = -normal.dot(origin);
        bool duplicate = false;
        for (int i = 0; i < polyhedron.m_faces.size(); ++i) {
            const auto& plane = polyhedron.m_faces[i].m_plane;
            if (normal.dot(btVector3(plane[0],plane[1],plane[2])) > .99999f && btFabs(distance-plane[3]) < 1e-6f) duplicate = true;
        }
        if (duplicate) continue;
        std::vector<int> indices;
        btVector3 center(0,0,0);
        for (int i = 0; i < size/3; ++i) if (btFabs(normal.dot(polyhedron.m_vertices[i])+distance) < 1e-6f) {
            indices.push_back(i); center += polyhedron.m_vertices[i];
        }
        center /= btScalar(indices.size());
        auto u = (polyhedron.m_vertices[indices[0]]-center).normalized();
        const auto v = normal.cross(u);
        std::stable_sort(indices.begin(),indices.end(),[&](int i,int j) {
            const auto x = polyhedron.m_vertices[i]-center,y = polyhedron.m_vertices[j]-center;
            return btAtan2(x.dot(v),x.dot(u)) < btAtan2(y.dot(v),y.dot(u));
        });
        btFace face;
        for (auto index : indices) face.m_indices.push_back(index);
        face.m_plane[0] = normal.x(); face.m_plane[1] = normal.y(); face.m_plane[2] = normal.z(); face.m_plane[3] = distance;
        polyhedron.m_faces.push_back(face);
        for (size_t i = 0; i < indices.size(); ++i) {
            auto edge = polyhedron.m_vertices[indices[(i+1)%indices.size()]]-polyhedron.m_vertices[indices[i]];
            if (edge.length2() < 1e-14f) continue;
            edge.normalize(); bool known = false;
            for (int j = 0; j < polyhedron.m_uniqueEdges.size(); ++j) if (btFabs(edge.dot(polyhedron.m_uniqueEdges[j])) > .99999f) known = true;
            if (!known) polyhedron.m_uniqueEdges.push_back(edge);
        }
    }
    if (polyhedron.m_faces.size() < 4) { invalid(env,"Clipped hull requires finite convex volume"); return; }
    polyhedron.initialize2(); hull.setPolyhedralFeatures(polyhedron);
}

template<class Scalar>
static void configureRows(JNIEnv* env,jlong id,const std::vector<Scalar>& cs,const std::vector<Scalar>& bs) {
    auto& solver = reinterpret_cast<Session*>(id)->solver;
    const size_t count = bs.size() / 3;
    if (bs.size() != count * 3 || cs.size() != count * solver.participants.size() * 6) {
        invalid(env, "Expected six coefficients per body and target/lower/upper per row"); return;
    }
    for (auto v : cs) if (!std::isfinite(v)) { invalid(env, "Finite Jacobian required"); return; }
    for (auto v : bs) if (!std::isfinite(v)) { invalid(env, "Finite bounds required"); return; }
    std::vector<Row> rows;
    for (int r = 0; r < count; ++r) {
        Row row;
        row.target = bs[r*3]; row.lower = bs[r*3+1]; row.upper = bs[r*3+2];
        // The existing float API reserves +/-Float.MAX_VALUE for unbounded
        // rows. Widening the scalar ABI must preserve that classification.
        if constexpr (sizeof(Scalar)==sizeof(jfloat)) {
            if (bs[r*3+1]==-std::numeric_limits<jfloat>::max()) row.lower=-std::numeric_limits<btScalar>::max();
            if (bs[r*3+2]==std::numeric_limits<jfloat>::max()) row.upper=std::numeric_limits<btScalar>::max();
        }
        if (row.lower > row.upper) { invalid(env, "Ordered impulse bounds required"); return; }
        for (size_t i = 0; i < solver.participants.size(); ++i) {
            const auto* p = cs.data() + (r*solver.participants.size()+i)*6;
            row.terms.push_back({{btScalar(p[0]),btScalar(p[1]),btScalar(p[2])},
                {btScalar(p[3]),btScalar(p[4]),btScalar(p[5])}});
        }
        rows.push_back(std::move(row));
    }
    solver.rows = std::move(rows); solver.invalidIsland = false;
}

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MultiBodyRows_configure(
    JNIEnv* env, jclass, jlong id, jfloatArray coefficients, jfloatArray bounds) {
    if (!id || !coefficients || !bounds) { invalid(env,"Live session and row data required"); return; }
    std::vector<jfloat> cs(env->GetArrayLength(coefficients)),bs(env->GetArrayLength(bounds));
    env->GetFloatArrayRegion(coefficients,0,cs.size(),cs.data());
    env->GetFloatArrayRegion(bounds,0,bs.size(),bs.data());
    if (!env->ExceptionCheck()) configureRows(env,id,cs,bs);
}

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MultiBodyRows_configureDp(
    JNIEnv* env,jclass,jlong id,jdoubleArray coefficients,jdoubleArray bounds) {
    if (sizeof(btScalar)!=sizeof(jdouble)) { invalid(env,"Double Bullet scalar ABI required"); return; }
    if (!id || !coefficients || !bounds) { invalid(env,"Live session and row data required"); return; }
    std::vector<jdouble> cs(env->GetArrayLength(coefficients)),bs(env->GetArrayLength(bounds));
    env->GetDoubleArrayRegion(coefficients,0,cs.size(),cs.data());
    env->GetDoubleArrayRegion(bounds,0,bs.size(),bs.data());
    if (!env->ExceptionCheck()) configureRows(env,id,cs,bs);
}

extern "C" JNIEXPORT jint JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MultiBodyRows_scalarBytes(JNIEnv*,jclass) {
    return sizeof(btScalar);
}

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MultiBodyRows_configureCompliance(
    JNIEnv* env,jclass,jlong id,jfloatArray values) {
    if (!id || !values) { invalid(env,"Live session and compliance values required"); return; }
    auto& rows = reinterpret_cast<Session*>(id)->solver.rows;
    if (env->GetArrayLength(values) != int(rows.size())) { invalid(env,"One compliance per row required"); return; }
    std::vector<jfloat> compliance(rows.size());
    env->GetFloatArrayRegion(values,0,compliance.size(),compliance.data());
    for (auto value : compliance) if (!std::isfinite(value) || value < 0) { invalid(env,"Nonnegative finite compliance required"); return; }
    for (size_t r = 0; r < rows.size(); ++r) rows[r].compliance = compliance[r];
}

extern "C" JNIEXPORT jlongArray JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MultiBodyRows_readBlockStats(JNIEnv* env, jclass, jlong id) {
    if (!id) { invalid(env, "Live session required"); return nullptr; }
    const auto& solver = reinterpret_cast<Session*>(id)->solver;
    const jlong stats[]{solver.blockSolves,solver.blockFallbacks,solver.projectedSolves};
    auto result = env->NewLongArray(3);
    if (result) env->SetLongArrayRegion(result,0,3,stats);
    return result;
}

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MultiBodyRows_configureComplianceDp(
    JNIEnv* env,jclass,jlong id,jdoubleArray values) {
    if(sizeof(btScalar)!=sizeof(jdouble)) {invalid(env,"Double Bullet scalar ABI required");return;}
    if(!id || !values) {invalid(env,"Live session and compliance values required");return;}
    auto& rows=reinterpret_cast<Session*>(id)->solver.rows;
    if(env->GetArrayLength(values)!=int(rows.size())) {invalid(env,"One compliance per row required");return;}
    std::vector<jdouble> compliance(rows.size());
    env->GetDoubleArrayRegion(values,0,compliance.size(),compliance.data());
    if(env->ExceptionCheck()) return;
    for(auto value:compliance) if(!std::isfinite(value) || value<0) {invalid(env,"Nonnegative finite compliance required");return;}
    for(size_t r=0;r<rows.size();++r) rows[r].compliance=compliance[r];
}

extern "C" JNIEXPORT jfloatArray JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MultiBodyRows_readBlockRejections(JNIEnv* env, jclass, jlong id) {
    if (!id) { invalid(env,"Live session required"); return nullptr; }
    const auto& solver = reinterpret_cast<Session*>(id)->solver;
    const jfloat values[]{jfloat(solver.incompatibleBlocks),jfloat(solver.boundedBlocks),
        solver.worstIncompatibility,solver.worstBoundExcess,jfloat(solver.incompatibleRow),jfloat(solver.boundedRow)};
    auto result = env->NewFloatArray(6);
    if (result) env->SetFloatArrayRegion(result,0,6,values);
    return result;
}

extern "C" JNIEXPORT jfloatArray JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MultiBodyRows_readContactImpulses(JNIEnv* env,jclass,jlong id) {
    if (!id) { invalid(env,"Live session required"); return nullptr; }
    const auto& values = reinterpret_cast<Session*>(id)->solver.lastContactImpulses;
    auto result = env->NewFloatArray(values.size());
    if (result && !values.empty()) env->SetFloatArrayRegion(result,0,values.size(),values.data());
    return result;
}

extern "C" JNIEXPORT jdoubleArray JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MultiBodyRows_readContactImpulsesDp(JNIEnv* env,jclass,jlong id) {
    if (!id) { invalid(env,"Live session required"); return nullptr; }
    const auto& values = reinterpret_cast<Session*>(id)->solver.lastContactImpulsesDp;
    auto result = env->NewDoubleArray(values.size());
    if (result && !values.empty()) env->SetDoubleArrayRegion(result,0,values.size(),values.data());
    return result;
}

extern "C" JNIEXPORT jdoubleArray JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MultiBodyRows_readContactSolveState(JNIEnv* env,jclass,jlong id) {
    if (!id) { invalid(env,"Live session required"); return nullptr; }
    const auto& values=reinterpret_cast<Session*>(id)->solver.lastContactSolveState;
    auto result=env->NewDoubleArray(values.size());
    if(result && !values.empty()) env->SetDoubleArrayRegion(result,0,values.size(),values.data());
    return result;
}

extern "C" JNIEXPORT jfloatArray JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MultiBodyRows_readSolveWork(JNIEnv* env,jclass,jlong id) {
    if (!id) { invalid(env,"Live session required"); return nullptr; }
    const auto& values = reinterpret_cast<Session*>(id)->solver.lastSolveWork;
    auto result = env->NewFloatArray(values.size());
    if (result && !values.empty()) env->SetFloatArrayRegion(result,0,values.size(),values.data());
    return result;
}

extern "C" JNIEXPORT jfloatArray JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MultiBodyRows_readContactRows(JNIEnv* env,jclass,jlong id) {
    if (!id) { invalid(env,"Live session required"); return nullptr; }
    const auto& values = reinterpret_cast<Session*>(id)->solver.lastContactRows;
    auto result = env->NewFloatArray(values.size());
    if (result) env->SetFloatArrayRegion(result,0,values.size(),values.data());
    return result;
}

extern "C" JNIEXPORT jdoubleArray JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MultiBodyRows_readMomentumAudit(JNIEnv* env,jclass,jlong id) {
    if (!id) { invalid(env,"Live session required"); return nullptr; }
    const auto& values = reinterpret_cast<Session*>(id)->solver.lastMomentumAudit;
    auto result = env->NewDoubleArray(values.size());
    if (result && !values.empty()) env->SetDoubleArrayRegion(result,0,values.size(),values.data());
    return result;
}

// Independent, read-only box-pair queries at the caller's current native pose.
// No dispatcher/manifold, world cache, shape, or material state is modified.
extern "C" JNIEXPORT jfloatArray JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MultiBodyRows_inspectBoxPair(JNIEnv* env,jclass,jlong a,jlong b) {
    if (!a || !b) { invalid(env,"Two live box bodies required"); return nullptr; }
    const auto* first = reinterpret_cast<const btCollisionObject*>(a);
    const auto* second = reinterpret_cast<const btCollisionObject*>(b);
    const btCollisionObject* bodies[]{first,second};
    const btBoxShape* shapes[2]; btTransform transforms[2];
    for (int i = 0; i < 2; ++i) {
        const auto* shape = bodies[i]->getCollisionShape(); transforms[i] = bodies[i]->getWorldTransform();
        if (shape->isCompound()) {
            const auto* compound = static_cast<const btCompoundShape*>(shape);
            if (compound->getNumChildShapes() != 1) { invalid(env,"Single box child required"); return nullptr; }
            shape = compound->getChildShape(0); transforms[i] *= compound->getChildTransform(0);
        }
        if (shape->getShapeType() != BOX_SHAPE_PROXYTYPE) { invalid(env,"Installed box pair required"); return nullptr; }
        shapes[i] = static_cast<const btBoxShape*>(shape);
    }
    struct BoxWitness final : btPointCollector {
        int count = 0;
        void addContactPoint(const btVector3& normal,const btVector3& point,btScalar depth) override {
            ++count; btPointCollector::addContactPoint(normal,point,depth);
        }
    } sat;
    btDiscreteCollisionDetectorInterface::ClosestPointInput input;
    input.m_transformA = transforms[0]; input.m_transformB = transforms[1]; input.m_maximumDistanceSquared = 1;
    btBoxBoxDetector detector(shapes[0],shapes[1]); detector.getClosestPoints(input,sat,nullptr);
    btVoronoiSimplexSolver simplex; btGjkEpaPenetrationDepthSolver penetration;
    btGjkPairDetector gjk(shapes[0],shapes[1],&simplex,&penetration); btPointCollector witness;
    gjk.getClosestPoints(input,witness,nullptr);
    btVector3 minA,maxA,minB,maxB;
    shapes[0]->getAabb(transforms[0],minA,maxA); shapes[1]->getAabb(transforms[1],minB,maxB);
    const auto normal = witness.m_hasResult ? witness.m_normalOnBInWorld : btVector3(0,0,0);
    const jfloat values[]{jfloat(sat.count),sat.m_hasResult ? sat.m_distance : BT_LARGE_FLOAT,
        witness.m_hasResult ? witness.m_distance : BT_LARGE_FLOAT,normal.x(),normal.y(),normal.z(),
        btMax(minA.x()-maxB.x(),minB.x()-maxA.x()),btMax(minA.y()-maxB.y(),minB.y()-maxA.y()),
        btMax(minA.z()-maxB.z(),minB.z()-maxA.z()),minA.y(),maxB.y(),shapes[0]->getMargin(),shapes[1]->getMargin()};
    auto result = env->NewFloatArray(13); if (result) env->SetFloatArrayRegion(result,0,13,values); return result;
}

// Set up a separate, fresh reference fixture from exact native snapshots. A
// quaternion round trip changes a near-contact box's separation by float ULPs;
// that is not an equivalent oracle for testing dispatcher restoration.
extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MultiBodyRows_copyReferenceState(JNIEnv* env,jclass,jlong source,jlong target) {
    if (!source || !target || source == target) { invalid(env,"Distinct source and fresh reference body required"); return; }
    const auto& from = *reinterpret_cast<const btRigidBody*>(source);
    auto& to = *reinterpret_cast<btRigidBody*>(target);
    to.setWorldTransform(from.getWorldTransform()); to.setInterpolationWorldTransform(from.getInterpolationWorldTransform());
    to.setLinearVelocity(from.getLinearVelocity()); to.setAngularVelocity(from.getAngularVelocity());
    to.setInterpolationLinearVelocity(from.getInterpolationLinearVelocity()); to.setInterpolationAngularVelocity(from.getInterpolationAngularVelocity());
    to.setInvInertiaDiagLocal(from.getInvInertiaDiagLocal()); to.updateInertiaTensor();
}

extern "C" JNIEXPORT jfloatArray JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MultiBodyRows_readPhysicalWork(JNIEnv* env,jclass,jlong id) {
    if (!id) { invalid(env,"Live session required"); return nullptr; }
    const auto& values = reinterpret_cast<Session*>(id)->solver.lastPhysicalWork;
    auto result = env->NewFloatArray(values.size());
    if (result && !values.empty()) env->SetFloatArrayRegion(result,0,values.size(),values.data());
    return result;
}

extern "C" JNIEXPORT jdoubleArray JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MultiBodyRows_readPreciseWork(JNIEnv* env,jclass,jlong id) {
    if (!id) { invalid(env,"Live session required"); return nullptr; }
    const auto& values = reinterpret_cast<Session*>(id)->solver.lastPreciseWork;
    auto result = env->NewDoubleArray(values.size());
    if (result) env->SetDoubleArrayRegion(result,0,values.size(),values.data());
    return result;
}

extern "C" JNIEXPORT jfloatArray JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MultiBodyRows_readContactGeometry(JNIEnv* env,jclass,jlong id) {
    if (!id) { invalid(env,"Live session required"); return nullptr; }
    const auto& values = reinterpret_cast<Session*>(id)->solver.lastContactGeometry;
    auto result = env->NewFloatArray(values.size());
    if (result && !values.empty()) env->SetFloatArrayRegion(result,0,values.size(),values.data());
    return result;
}

extern "C" JNIEXPORT jfloatArray JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MultiBodyRows_readFaceCandidates(JNIEnv* env,jclass,jlong id) {
    if (!id) { invalid(env,"Live session required"); return nullptr; }
    const auto& values = reinterpret_cast<Session*>(id)->solver.lastFaceCandidates;
    auto result = env->NewFloatArray(values.size());
    if (result && !values.empty()) env->SetFloatArrayRegion(result,0,values.size(),values.data());
    return result;
}

extern "C" JNIEXPORT jfloatArray JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MultiBodyRows_readGjkCandidates(JNIEnv* env,jclass,jlong id) {
    if (!id) { invalid(env,"Live session required"); return nullptr; }
    const auto& values = reinterpret_cast<Session*>(id)->solver.lastGjkCandidates;
    auto result = env->NewFloatArray(values.size());
    if (result && !values.empty()) env->SetFloatArrayRegion(result,0,values.size(),values.data());
    return result;
}

extern "C" JNIEXPORT jfloatArray JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MultiBodyRows_readImpulses(JNIEnv* env, jclass, jlong id) {
    if (!id) { invalid(env, "Live session required"); return nullptr; }
    const auto& solver = reinterpret_cast<Session*>(id)->solver;
    if (solver.invalidIsland) { invalid(env, "Multi-body participants were split across islands"); return nullptr; }
    std::vector<jfloat> out(solver.participants.size()*6 + solver.rows.size(), 0);
    for (size_t r = 0; r < solver.rows.size(); ++r) {
        const auto& row = solver.rows[r];
        out[solver.participants.size()*6+r] = row.impulse;
        for (size_t i = 0; i < solver.participants.size(); ++i) for (int axis = 0; axis < 3; ++axis) {
            out[i*6+axis] += row.terms[i].linear[axis] * row.impulse;
            out[i*6+axis+3] += row.terms[i].angular[axis] * row.impulse;
        }
    }
    auto result = env->NewFloatArray(out.size());
    if (result) env->SetFloatArrayRegion(result, 0, out.size(), out.data());
    return result;
}

extern "C" JNIEXPORT jdoubleArray JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MultiBodyRows_readImpulsesDp(JNIEnv* env,jclass,jlong id) {
    if (!id) { invalid(env,"Live session required"); return nullptr; }
    const auto& solver = reinterpret_cast<Session*>(id)->solver;
    if (solver.invalidIsland) { invalid(env,"Multi-body participants were split across islands"); return nullptr; }
    std::vector<jdouble> out(solver.participants.size()*6+solver.rows.size(),0);
    for (size_t r=0;r<solver.rows.size();++r) {
        const auto& row=solver.rows[r]; out[solver.participants.size()*6+r]=row.impulse;
        for (size_t i=0;i<solver.participants.size();++i) for (int axis=0;axis<3;++axis) {
            out[i*6+axis]+=double(row.terms[i].linear[axis])*row.impulse;
            out[i*6+axis+3]+=double(row.terms[i].angular[axis])*row.impulse;
        }
    }
    auto result=env->NewDoubleArray(out.size());
    if (result) env->SetDoubleArrayRegion(result,0,out.size(),out.data());
    return result;
}

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MultiBodyRows_uninstall(JNIEnv* env, jclass, jlong id) {
    if (!id) { invalid(env, "Live session required"); return; }
    auto* session = reinterpret_cast<Session*>(id);
    std::lock_guard<std::mutex> lock(sessionMutex);
    if (session->world->getConstraintSolver() != &session->solver) { invalid(env, "World solver changed during experiment"); return; }
    auto* dispatcher = static_cast<btCollisionDispatcher*>(session->world->getDispatcher());
    // Destroy cached algorithms before their test-only factories/audit owners.
    // The original world may be stepped again after this session closes.
    for (int i = 0; i < session->world->getNumCollisionObjects(); ++i) {
        auto* proxy = session->world->getCollisionObjectArray()[i]->getBroadphaseHandle();
        if (proxy) session->world->getBroadphase()->getOverlappingPairCache()->cleanProxyFromPairs(proxy,dispatcher);
    }
    session->world->setConstraintSolver(session->original);
    if (session->solver.profile) std::fprintf(stderr,
        "endpoint_profile bodies=%zu rows=%zu steps=%zu setup=%g contact=%g iteration=%g finish=%g seconds\n",
        session->solver.participants.size(),session->solver.rows.size(),session->solver.profileSteps,
        session->solver.setupSeconds,session->solver.contactSeconds,session->solver.iterationSeconds,session->solver.finishSeconds);
    if (session->solver.profile) std::fprintf(stderr,
        "endpoint_profile_detail rank=%zu gram=%g factor=%g projection=%g moving=%g block=%g projected=%g seconds\n",
        session->solver.gramRank,session->solver.gramSeconds,session->solver.factorSeconds,session->solver.projectionSeconds,
        session->solver.movingSeconds,session->solver.blockSeconds,session->solver.projectedSeconds);
    if (session->solver.profile) std::fprintf(stderr,"endpoint_friction setup=%g solve=%g seconds\n",
        session->solver.frictionSetupSeconds,session->solver.frictionSolveSeconds);
    if (session->solver.profile) std::fprintf(stderr,"endpoint_sparse success=%zu fallback=%zu failureRank=%zu pivot=%g\n",
        session->solver.sparseSuccesses,session->solver.sparseFailures,session->solver.sparseFailureRank,session->solver.sparseFailurePivot);
    session->contactFactory->m_numPerturbationIterations = session->perturbations;
    session->contactFactory->m_minimumPointsPerturbationThreshold = session->minimumContactPoints;
    session->world->getDispatchInfo().m_enableSatConvex = session->satConvex;
    if (session->faceFactory) static_cast<btCollisionDispatcher*>(session->world->getDispatcher())->registerCollisionCreateFunc(
        CONVEX_HULL_SHAPE_PROXYTYPE,TRIANGLE_SHAPE_PROXYTYPE,session->contactFactory);
    dispatcher->registerCollisionCreateFunc(COMPOUND_SHAPE_PROXYTYPE,BOX_SHAPE_PROXYTYPE,session->originalCompoundBox);
    dispatcher->registerCollisionCreateFunc(BOX_SHAPE_PROXYTYPE,COMPOUND_SHAPE_PROXYTYPE,session->originalBoxCompound);
    sessions.erase(session->world);
    delete session;
}
