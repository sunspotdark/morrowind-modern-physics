#ifndef OPENMW_MWPHYSICS_PHYSICSSYSTEM_H
#define OPENMW_MWPHYSICS_PHYSICSSYSTEM_H

#include <algorithm>
#include <array>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <span>
#include <unordered_map>
#include <variant>

#include <osg/BoundingBox>
#include <osg/Matrixf>
#include <osg/Quat>

#include <LinearMath/btQuaternion.h>
#include <LinearMath/btVector3.h>

#include <components/misc/framestats.hpp>
#include <components/vfs/pathutil.hpp>

#include "../mwworld/ptr.hpp"

#include "collisiontype.hpp"
#include "ragdoll.hpp"
#include "raycasting.hpp"

namespace Resource
{
    struct BulletShape;
    class BulletShapeManager;
    class ResourceSystem;
}

class btCollisionWorld;
class btDiscreteDynamicsWorld;
class btConstraintSolver;
struct btOverlapFilterCallback;
class btIDebugDraw;
class btBroadphaseInterface;
class btDefaultCollisionConfiguration;
class btCollisionDispatcher;
class btCollisionObject;
class btCollisionShape;
class btVector3;

namespace ESMTerrain
{
    class LandObject;
}

namespace MWPhysics
{
    class HeightField;
    class Object;
    class Actor;
    class PhysicsTaskScheduler;
    class Projectile;
    class Ragdoll;
    enum ScriptedCollisionType : char;

    using ActorMap = std::unordered_map<const MWWorld::LiveCellRefBase*, std::shared_ptr<Actor>>;

    struct ThrownObjectHit
    {
        MWWorld::Ptr mVictim;
        MWWorld::Ptr mObject;
        float mSpeed;
    };

    /// A simulated item or a ragdoll's part hitting something (see PhysicsSystem::takeImpacts).
    struct Impact
    {
        MWWorld::Ptr mBody; // the item, or the dead actor
        MWWorld::Ptr mOther; // the other item or body, or the static or door hit; empty for terrain
        bool mOtherSimulated;
        bool mOtherTerrain;
        osg::Vec3f mPoint;
        osg::Vec3f mNormal; // towards mBody
        float mSpeed; // the change of speed at the contact
        float mBodyMass;
    };

    /// Inverse of Misc::Convert::makeOsgQuat: the ESM rotation (x, y, z) of an object with this orientation.
    osg::Vec3f quatToEsmRotation(const osg::Quat& quat);

    struct ContactPoint
    {
        MWWorld::Ptr mObject;
        osg::Vec3f mPoint;
        osg::Vec3f mNormal;
    };

    struct LOSRequest
    {
        LOSRequest(const std::weak_ptr<Actor>& a1, const std::weak_ptr<Actor>& a2);
        std::array<std::weak_ptr<Actor>, 2> mActors;
        std::array<const Actor*, 2> mRawActors;
        bool mResult;
        bool mStale;
        int mAge;
    };
    bool operator==(const LOSRequest& lhs, const LOSRequest& rhs) noexcept;

    struct ActorFrameData
    {
        ActorFrameData(Actor& actor, bool inert, bool waterCollision, float slowFall, float waterlevel, bool isPlayer);
        osg::Vec3f mPosition;
        osg::Vec3f mInertia;
        const btCollisionObject* mStandingOn;
        bool mIsOnGround;
        bool mIsOnSlope;
        bool mWalkingOnWater;
        const bool mInert;
        btCollisionObject* mCollisionObject;
        const float mSwimLevel;
        const float mSlowFall;
        osg::Vec2f mRotation;
        osg::Vec3f mMovement;
        osg::Vec3f mLastStuckPosition;
        const float mWaterlevel;
        const float mHalfExtentsZ;
        float mOldHeight;
        unsigned int mStuckFrames;
        const bool mFlying;
        const bool mWasOnGround;
        const bool mIsAquatic;
        const bool mWaterCollision;
        const bool mSkipCollisionDetection;
        const bool mIsPlayer;
    };

    struct ProjectileFrameData
    {
        explicit ProjectileFrameData(Projectile& projectile);
        osg::Vec3f mPosition;
        osg::Vec3f mMovement;
        const btCollisionObject* mCaster;
        const btCollisionObject* mCollisionObject;
        Projectile* mProjectile;
    };

    struct WorldFrameData
    {
        WorldFrameData();
        bool mIsInStorm;
        osg::Vec3f mStormDirection;
    };

    template <class Ptr, class FrameData>
    class SimulationImpl
    {
    public:
        explicit SimulationImpl(const std::weak_ptr<Ptr>& ptr, FrameData&& data)
            : mPtr(ptr)
            , mData(data)
        {
        }

        std::optional<std::pair<std::shared_ptr<Ptr>, std::reference_wrapper<FrameData>>> lock()
        {
            if (auto locked = mPtr.lock())
                return { { std::move(locked), std::ref(mData) } };
            return std::nullopt;
        }

    private:
        std::weak_ptr<Ptr> mPtr;
        FrameData mData;
    };

    using ActorSimulation = SimulationImpl<Actor, ActorFrameData>;
    using ProjectileSimulation = SimulationImpl<Projectile, ProjectileFrameData>;
    using Simulation = std::variant<ActorSimulation, ProjectileSimulation>;

    class PhysicsSystem : public RayCastingInterface
    {
    public:
        PhysicsSystem(Resource::ResourceSystem* resourceSystem, std::unique_ptr<btIDebugDraw> debugDrawer);
        virtual ~PhysicsSystem();

        Resource::BulletShapeManager* getShapeManager();

        void enableWater(float height);
        void setWaterHeight(float height);
        void disableWater();

        void addObject(const MWWorld::Ptr& ptr, VFS::Path::NormalizedView mesh, osg::Quat rotation,
            int collisionType = CollisionType_World);
        /// Add an object simulated as a rigid body (knocked around by actors, falls under gravity).
        void addDynamicObject(
            const MWWorld::Ptr& ptr, VFS::Path::NormalizedView mesh, osg::Quat rotation, float mass, bool metal,
            bool projectile);

        /// Turn a dead actor's body into a ragdoll: bones are the starting world matrices of
        /// Ragdoll::getRequiredBones(), kick how the killing blow throws it (on top of how it was moving).
        /// @return false if it can't be (missing bones)
        bool createRagdoll(const MWWorld::Ptr& actor, const std::map<std::string, osg::Matrixf, std::less<>>& bones,
            const osg::Vec3f& kick);
        /// The simulated bones of the actor's ragdoll (world matrices, parents first); empty without one.
        std::vector<std::pair<std::string, osg::Matrixf>> getRagdollBonePoses(const MWWorld::ConstPtr& actor) const;
        /// What getRagdollBonePoses gave last.
        std::vector<std::pair<std::string, osg::Matrixf>> getLastRagdollBonePoses(const MWWorld::ConstPtr& actor) const;
        /// For any skinned body (see Ragdoll::fromSkeleton). @return false if it can't be made.
        bool createSkinnedRagdoll(
            const MWWorld::Ptr& actor, const std::vector<Ragdoll::SkinnedBone>& bones, const osg::Vec3f& kick);
        /// For a body built of rigid pieces (see Ragdoll::fromRigidPieces). @return false if it can't be made.
        bool createRigidPieceRagdoll(
            const MWWorld::Ptr& actor, const std::vector<Ragdoll::RigidPiece>& pieces, const osg::Vec3f& kick);
        /// A dead actor in one piece, which its model follows.
        bool createCorpseBody(const MWWorld::Ptr& actor);
        void addRagdoll(const MWWorld::Ptr& actor, std::unique_ptr<Ragdoll> ragdoll);
        /// Throw away ragdolls that came apart (see Ragdoll::hasComeApart); duration is the time since the last
        /// call. @return their actors
        std::vector<MWWorld::Ptr> removeFailedRagdolls(float duration);
        /// Make the ragdoll start out still and asleep (one that was lying there before).
        void settleRagdoll(const MWWorld::ConstPtr& actor);
        void removeRagdoll(const MWWorld::ConstPtr& actor);
        bool hasRagdoll(const MWWorld::ConstPtr& actor) const;
        /// Push the dead actor's ragdoll where it was hit (point, world space) with impulse. False without one.
        bool strikeRagdoll(const MWWorld::ConstPtr& actor, const osg::Vec3f& point, const osg::Vec3f& impulse);

        /// A simulated object was just created in the world (dropped, spawned): settle it onto the surface and
        /// let it fall. Objects loaded with a cell stay asleep where they were.
        void wakeNewObject(const MWWorld::Ptr& ptr);
        /// Fix a simulated object, asleep, with its tip driven into hitPoint (an arrow stuck in a wall).
        void stickObject(const MWWorld::Ptr& ptr, const osg::Vec3f& hitPoint);
        /// Send a simulated object (a projectile that glanced off something at hitPoint) away at velocity, its tip
        /// starting just short of the hit point.
        void deflectObject(const MWWorld::Ptr& ptr, const osg::Vec3f& hitPoint, const osg::Vec3f& velocity);
        /// Set a simulated object moving.
        void launchObject(const MWWorld::Ptr& ptr, const osg::Vec3f& velocity);

        // Carrying simulated objects (one at a time)
        bool canHoldObject(const MWWorld::ConstPtr& ptr) const;
        /// A corpse with a ragdoll is held by the part nearest the view (dragged along, not carried).
        bool holdObject(const MWWorld::Ptr& ptr, const osg::Vec3f& eye, const osg::Vec3f& viewDirection);
        /// Keep the held object in front of a viewer at eye, looking along direction (normalized).
        void setHoldView(const osg::Vec3f& eye, const osg::Vec3f& direction);
        /// Turn the held object relative to the viewer (radians).
        void rotateHeldObject(float yaw, float pitch);
        /// Drop the held object, or throw it along direction (normalized).
        void releaseHeldObject(bool throwObject, const osg::Vec3f& direction);
        bool isHoldingObject() const;

        /// If ptr is a simulated object, change its velocity by velocityChange as if struck at point by a blow coming
        /// from source. Returns whether it was.
        bool strikeObject(const MWWorld::Ptr& ptr, const osg::Vec3f& velocityChange, const osg::Vec3f& point,
            const osg::Vec3f& source);
        struct DynamicObjectInfo
        {
            MWWorld::Ptr mPtr;
            osg::Vec3f mCenter; // center of mass
            float mRadius; // of a sphere around the simulated shape
        };
        /// Simulated objects whose center of mass is within radius of center, nearest first.
        std::vector<DynamicObjectInfo> getDynamicObjectsInRange(const osg::Vec3f& center, float radius) const;

        /// Push simulated objects away from center, up to speed at the center and nothing at radius.
        void explode(const osg::Vec3f& center, float radius, float speed);

        /// Actors hit by objects the player threw, since the last call.
        std::vector<ThrownObjectHit> takeThrownObjectHits();
        /// Collect impacts with at least this change of speed (0: don't).
        void setImpactMinSpeed(float speed);
        /// Impacts since the last call.
        std::vector<Impact> takeImpacts();
        void addActor(const MWWorld::Ptr& ptr, VFS::Path::NormalizedView mesh);

        int addProjectile(
            const MWWorld::Ptr& caster, const osg::Vec3f& position, VFS::Path::NormalizedView mesh, bool computeRadius);
        void setCaster(int projectileId, const MWWorld::Ptr& caster);
        void removeProjectile(const int projectileId);

        void updatePtr(const MWWorld::Ptr& old, const MWWorld::Ptr& updated);

        Actor* getActor(const MWWorld::Ptr& ptr);
        const Actor* getActor(const MWWorld::ConstPtr& ptr) const;

        const Object* getObject(const MWWorld::ConstPtr& ptr) const;

        Projectile* getProjectile(int projectileId) const;

        // Object or Actor
        void remove(const MWWorld::Ptr& ptr);

        void updateScale(const MWWorld::Ptr& ptr);
        void updateRotation(const MWWorld::Ptr& ptr, osg::Quat rotate);
        void updatePosition(const MWWorld::Ptr& ptr);

        void addHeightField(const float* heights, int x, int y, int size, int verts, float minH, float maxH,
            std::shared_ptr<const ESMTerrain::LandObject> holdObject);

        void removeHeightField(int x, int y);

        const HeightField* getHeightField(int x, int y) const;

        bool toggleCollisionMode();

        /// Determine new position based on all queued movements, then clear the list.
        void stepSimulation(float dt, bool skipSimulation, Misc::FrameClock::time_point statsEpoch,
            unsigned int frameNumber, Misc::FrameStats& stats);

        /// Apply new positions to actors and simulated objects
        /// @return the dead actors moved along with their bodies (ragdolls)
        std::vector<MWWorld::Ptr> moveActors();
        void debugDraw();

        std::vector<MWWorld::Ptr> getCollisions(const MWWorld::ConstPtr& ptr, int collisionGroup,
            int collisionMask) const; ///< get handles this object collides with
        std::vector<ContactPoint> getCollisionsPoints(
            const MWWorld::ConstPtr& ptr, int collisionGroup, int collisionMask) const;
        osg::Vec3f traceDown(const MWWorld::Ptr& ptr, const osg::Vec3f& position, float maxHeight);

        /// @param ignore Optional, a list of Ptr to ignore in the list of results. targets are actors to filter for,
        /// ignoring all other actors.
        RayCastingResult castRay(const osg::Vec3f& from, const osg::Vec3f& to,
            const std::vector<MWWorld::ConstPtr>& ignore = {}, const std::vector<MWWorld::Ptr>& targets = {},
            int mask = CollisionType_Default, int group = 0xff) const override;
        using RayCastingInterface::castRay;

        RayCastingResult castSphere(const osg::Vec3f& from, const osg::Vec3f& to, float radius,
            int mask = CollisionType_Default, int group = 0xff) const override;

        /// Return true if actor1 can see actor2.
        bool getLineOfSight(const MWWorld::ConstPtr& actor1, const MWWorld::ConstPtr& actor2) const override;

        bool isOnGround(const MWWorld::Ptr& actor);

        bool canMoveToWaterSurface(const MWWorld::ConstPtr& actor, const float waterlevel);

        /// Get physical half extents (scaled) of the given actor.
        osg::Vec3f getHalfExtents(const MWWorld::ConstPtr& actor) const;

        /// Get physical half extents (not scaled) of the given actor.
        osg::Vec3f getOriginalHalfExtents(const MWWorld::ConstPtr& actor) const;

        /// @see MWPhysics::Actor::getRenderingHalfExtents
        osg::Vec3f getRenderingHalfExtents(const MWWorld::ConstPtr& actor) const;

        /// Get the position of the collision shape for the actor. Use together with getHalfExtents() to get the
        /// collision bounds in world space.
        /// @note The collision shape's origin is in its center, so the position returned can be described as center of
        /// the actor collision box in world space.
        osg::Vec3f getCollisionObjectPosition(const MWWorld::ConstPtr& actor) const;

        /// Get the configured duration of a single physics step in seconds.
        float getPhysicsDt() const { return mPhysicsDt; }

        /// Get bounding box in world space of the given object.
        osg::BoundingBox getBoundingBox(const MWWorld::ConstPtr& object) const;

        /// Queues velocity movement for a Ptr. If a Ptr is already queued, its velocity will
        /// be overwritten. Valid until the next call to stepSimulation
        void queueObjectMovement(const MWWorld::Ptr& ptr, const osg::Vec3f& velocity);

        /// Clear the queued movements list without applying.
        void clearQueuedMovement();

        /// Return true if \a actor has been standing on \a object in this frame
        /// This will trigger whenever the object is directly below the actor.
        /// It doesn't matter if the actor is stationary or moving.
        bool isActorStandingOn(const MWWorld::Ptr& actor, const MWWorld::ConstPtr& object) const;

        /// Get the handle of all actors standing on \a object in this frame.
        void getActorsStandingOn(const MWWorld::ConstPtr& object, std::vector<MWWorld::Ptr>& out) const;

        /// Return true if an object of the given type has collided with this object
        bool isObjectCollidingWith(const MWWorld::ConstPtr& object, ScriptedCollisionType type) const;

        /// Get the handle of all actors colliding with \a object in this frame.
        void getActorsCollidingWith(const MWWorld::ConstPtr& object, std::vector<MWWorld::Ptr>& out) const;

        bool toggleDebugRendering();

        /// Mark the given object as a 'non-solid' object. A non-solid object means that
        /// \a isOnSolidGround will return false for actors standing on that object.
        void markAsNonSolid(const MWWorld::ConstPtr& ptr);

        bool isOnSolidGround(const MWWorld::Ptr& actor) const;

        void updateAnimatedCollisionShape(const MWWorld::Ptr& object);

        template <class Function>
        void forEachAnimatedObject(Function&& function) const
        {
            std::for_each(mAnimatedObjects.begin(), mAnimatedObjects.end(), function);
        }

        bool isAreaOccupiedByOtherActor(
            const MWWorld::LiveCellRefBase* actor, const osg::Vec3f& position, float radius) const;

        void reportStats(unsigned int frameNumber, Misc::FrameStats& stats) const;
        void reportCollision(const btVector3& position, const btVector3& normal);

        float mPhysicsDt;

    private:
        void updateWater();

        void prepareSimulation(bool willSimulate, std::vector<Simulation>& simulations);

        void moveDynamicObjects();
        void placeOnSurface(Object& object);
        /// Move an object so the far end along its Y axis is depth past point, along that axis.
        void placeTipAt(Object& object, const osg::Vec3f& point, float depth);
        /// Simplified convex hull of a mesh's collision geometry, computed once per mesh.
        const std::vector<btVector3>& getHullPoints(VFS::Path::NormalizedView mesh, const Resource::BulletShape& shape);

        std::unique_ptr<btOverlapFilterCallback> mOverlapFilter;
        std::unique_ptr<btBroadphaseInterface> mBroadphase;
        std::unique_ptr<btDefaultCollisionConfiguration> mCollisionConfiguration;
        std::unique_ptr<btCollisionDispatcher> mDispatcher;
        std::unique_ptr<btConstraintSolver> mConstraintSolver;
        // A dynamics world, so it can simulate rigid bodies; most of the code only needs collision queries.
        std::unique_ptr<btDiscreteDynamicsWorld> mCollisionWorld;
        std::unique_ptr<PhysicsTaskScheduler> mTaskScheduler;

        std::unique_ptr<Resource::BulletShapeManager> mShapeManager;
        Resource::ResourceSystem* mResourceSystem;

        using ObjectMap = std::unordered_map<const MWWorld::LiveCellRefBase*, std::shared_ptr<Object>>;
        ObjectMap mObjects;

        std::vector<std::shared_ptr<Object>> mDynamicObjects; // subset of mObjects
        std::unordered_map<const MWWorld::LiveCellRefBase*, std::unique_ptr<Ragdoll>> mRagdolls;
        // How high each ragdoll's main part was last frame (for falling into water).
        std::unordered_map<const MWWorld::LiveCellRefBase*, float> mBodyHeights;
        bool mMovingDynamicObjects = false;
        float mHoldDistance = 0;
        btQuaternion mHoldRelativeRotation;
        bool mHoldingRagdoll = false;

        osg::Vec3f getDeathVelocity(const MWWorld::ConstPtr& actor) const;
        std::unordered_map<std::string, std::vector<btVector3>> mHullCache;
        std::set<std::string, std::less<>> mWarnedNoShape;

        std::map<Object*, bool> mAnimatedObjects; // stores pointers to elements in mObjects

        ActorMap mActors;

        using ProjectileMap = std::map<int, std::shared_ptr<Projectile>>;
        ProjectileMap mProjectiles;

        using HeightFieldMap = std::map<std::pair<int, int>, std::unique_ptr<HeightField>>;
        HeightFieldMap mHeightFields;

        bool mDebugDrawEnabled;

        float mTimeAccum;

        unsigned int mProjectileId;

        float mWaterHeight;
        bool mWaterEnabled;

        std::unique_ptr<btCollisionObject> mWaterCollisionObject;
        std::unique_ptr<btCollisionShape> mWaterCollisionShape;

        std::unique_ptr<btIDebugDraw> mDebugDrawer;

        std::size_t mSimulationsCounter = 0;
        std::array<std::vector<Simulation>, 2> mSimulations;
        std::vector<std::pair<MWWorld::Ptr, osg::Vec3f>> mActorsPositions;

        PhysicsSystem(const PhysicsSystem&);
        PhysicsSystem& operator=(const PhysicsSystem&);
    };
}

#endif
