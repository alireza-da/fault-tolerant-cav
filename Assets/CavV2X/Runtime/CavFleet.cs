using System;
using System.Collections.Generic;
using System.Linq;
using System.Reflection;
using System.Text;
using UnityEngine;
using ROS2;
using Awsim.Common;
using Awsim.Usecase.TrafficSimulation;

namespace CavV2X
{
    /// <summary>
    /// Turns <see cref="_cavCount"/> traffic cars into self driving connected vehicles
    /// (CAVs), each driven by its own cav_app process (cav-v2x/src/cav_v2x). 0 = off: the traffic
    /// is then untouched.
    ///
    /// Division of labour. The app decides the longitudinal acceleration from V2X messages. The NPC
    /// body keeps its lane, follows the vehicle directly in front (forward box cast, standing in for
    /// an on-board distance sensor) and stops at red lights: the applied speed is the lower of the
    /// app's and the NPC logic's. AWSIM's right-of-way logic reads the true state of every vehicle,
    /// which a real car cannot, so it is switched off for a CAV under app control by resetting
    /// YieldPhase before every step: from None one cognition step reaches at most
    /// EnteringIntersection / AtIntersection, which NpcVehicleDecisionStep ignores.
    /// While merging ahead the app may exceed the NPC's slow speed in turns, as the ego does.
    ///
    /// Until the first command, and whenever the app releases the vehicle (off its route), the
    /// vehicle is an ordinary NPC. If commands stop arriving it brakes.
    ///
    /// Topics (std_msgs/String, JSON): state out, see cav_v2x/fleet.py; commands in:
    /// {"id": 12, "accel": -1.5, "ahead": false, "release": false}.
    ///
    /// Runs after the traffic step (scene script, order 0) and before ActorStatePublisher (1000).
    /// </summary>
    [DefaultExecutionOrder(900)]
    public class CavFleet : MonoBehaviour
    {
        [SerializeField, Range(0, 40), Tooltip("Number of self driving traffic cars. 0 = off.")]
        int _cavCount = 0;
        [SerializeField] string _stateTopic = "/cav/fleet/state";
        [SerializeField] string _commandTopic = "/cav/fleet/cmd";
        [SerializeField, Range(1f, 20f)] float _publishHz = 5f;
        [SerializeField, Tooltip("Metres of route each CAV plans ahead (the app's horizon plus one vehicle).")]
        float _routeAhead = 130f;
        [SerializeField, Tooltip("Seconds without a command before a CAV brakes.")] float _commandTimeout = 0.5f;
        [SerializeField, Tooltip("m/s^2, applied when commands stop.")] float _failBrake = -3f;
        [SerializeField] float _maxAccel = 3.5f;
        [SerializeField] float _maxBrake = 8f;

        [Serializable]
        class Command
        {
            public uint id;
            public float accel;
            public bool ahead;
            public bool release;
        }

        class Slot
        {
            public NpcVehicleInternalState State;
            public float Speed;             // after the previous step
            public Command Command;
            public double CommandTime;
            public bool On;
        }

        readonly Dictionary<uint, Command> _received = new Dictionary<uint, Command>();   // written by the ROS thread
        IPublisher<std_msgs.msg.String> _publisher;
        ISubscription<std_msgs.msg.String> _subscription;
        NpcVehicleSimulator _simulator;
        Slot[] _slots;
        readonly HashSet<uint> _human = new HashSet<uint>();        // appeared while every slot was taken, or no car
        bool _failed;
        double _nextPublish;

        void FixedUpdate()
        {
            if (_cavCount <= 0 || _failed || !Ready())
                return;
            double now = Time.fixedTimeAsDouble;
            FillSlots();
            TakeCommands(now);
            foreach (var slot in _slots)
                if (slot.State != null)
                    Drive(slot, now, Time.fixedDeltaTime);

            if (now + 0.5 * Time.fixedDeltaTime >= _nextPublish)
            {
                Publish();
                _nextPublish = Math.Max(_nextPublish + 1.0 / _publishHz, now);
            }
        }

        bool Ready()
        {
            if (_publisher != null)
                return true;
            try
            {
                var traffic = FindFirstObjectByType<TrafficSimulator>();
                if (traffic == null)
                    return false;
                var field = typeof(TrafficSimulator).GetField("_npcVehicleSimulator", BindingFlags.Instance | BindingFlags.NonPublic)
                            ?? throw new MissingFieldException("TrafficSimulator._npcVehicleSimulator");
                _simulator = field.GetValue(traffic) as NpcVehicleSimulator;
                if (_simulator == null)
                    return false;                                      // not initialised yet
                _slots = Enumerable.Range(0, _cavCount).Select(_ => new Slot()).ToArray();
                var qos = new QosSettings(ReliabilityPolicy.QOS_POLICY_RELIABILITY_RELIABLE,
                                          DurabilityPolicy.QOS_POLICY_DURABILITY_VOLATILE,
                                          HistoryPolicy.QOS_POLICY_HISTORY_KEEP_LAST, 100).GetQosProfile();
                _subscription = AwsimRos2Node.CreateSubscription<std_msgs.msg.String>(_commandTopic, OnCommand, qos);
                _publisher = AwsimRos2Node.CreatePublisher<std_msgs.msg.String>(_stateTopic, qos);
                Debug.Log($"[CavV2X] CavFleet: {_cavCount} self driving traffic cars, commands on {_commandTopic}");
                return true;
            }
            catch (Exception e)
            {
                _failed = true;
                Debug.LogError($"[CavV2X] CavFleet disabled: {e.Message}");
                return false;
            }
        }

        void OnCommand(std_msgs.msg.String msg)
        {
            var c = JsonUtility.FromJson<Command>(msg.Data);
            lock (_received)
                _received[c.id] = c;
        }

        void TakeCommands(double now)
        {
            lock (_received)
            {
                foreach (var slot in _slots)
                    if (slot.State != null && _received.TryGetValue(slot.State.Vehicle.Id, out var c))
                    {
                        slot.Command = c;
                        slot.CommandTime = now;
                    }
                _received.Clear();
            }
        }

        // Deterministic for a traffic seed: a car that appears while a slot is free is self driving, any other
        // vehicle is human driven, both for life. So the number of self driving cars stays at _cavCount and
        // a human driven (perhaps silent or attacking) car never turns into a self driving one.
        void FillSlots()
        {
            foreach (var slot in _slots)
                if (slot.State != null && (slot.State.Vehicle == null || slot.State.ShouldDespawn))
                {
                    slot.State = null;
                    slot.Command = null;
                    slot.On = false;
                }
            foreach (var s in _simulator.VehicleStates)
            {
                if (s.Vehicle == null || s.ShouldDespawn || _human.Contains(s.Vehicle.Id) || _slots.Any(x => x.State == s))
                    continue;
                var free = IsCar(s.Vehicle.name) ? Array.Find(_slots, x => x.State == null) : null;
                if (free == null)
                {
                    _human.Add(s.Vehicle.Id);
                    continue;
                }
                free.State = s;
                free.Speed = s.Speed;
            }
        }

        static bool IsCar(string prefabName)
        {
            var n = prefabName.ToLowerInvariant();
            return !n.Contains("bus") && !n.Contains("truck");
        }

        void Drive(Slot slot, double now, float dt)
        {
            var s = slot.State;
            var c = slot.Command;
            slot.On = c != null && !c.release;
            if (slot.On)
            {
                bool stale = now - slot.CommandTime > _commandTimeout;
                float accel = stale ? _failBrake : Mathf.Clamp(c.accel, -_maxBrake, _maxAccel);
                float commanded = Mathf.Max(0f, slot.Speed + accel * dt);
                bool slowForTurnOnly = s.IsTurning && s.SpeedMode == NpcVehicleSpeedMode.Slow;
                s.Speed = !stale && c.ahead && slowForTurnOnly ? commanded : Mathf.Min(s.Speed, commanded);
                s.YieldPhase = NpcVehicleYieldPhase.None;              // for the next step
            }
            slot.Speed = s.Speed;
            ExtendRoute(s);
        }

        // NPCs choose their next lane only when they need it; a CAV knows its route further ahead.
        void ExtendRoute(NpcVehicleInternalState s)
        {
            if (s.FollowingLanes.Count == 0)
                return;
            float ahead = 0f;
            for (int i = 0; i < s.FollowingLanes.Count; i++)
            {
                var wps = s.FollowingLanes[i].Waypoints;
                for (int k = i == 0 ? Mathf.Max(1, s.WaypointIndex) : 1; k < wps.Length; k++)
                    ahead += Vector3.Distance(wps[k - 1], wps[k]);
            }
            while (ahead < _routeAhead && s.FollowingLanes.Count < 30)
            {
                var next = s.FollowingLanes[s.FollowingLanes.Count - 1].NextLanes;
                if (next == null || next.Count == 0 || !s.ExtendFollowingLane())
                    return;                                            // the road ends here
                var wps = s.FollowingLanes[s.FollowingLanes.Count - 1].Waypoints;
                for (int k = 1; k < wps.Length; k++)
                    ahead += Vector3.Distance(wps[k - 1], wps[k]);
            }
        }

        void Publish()
        {
            var json = new StringBuilder("{\"cavs\": [");
            bool first = true;
            for (int i = 0; i < _slots.Length; i++)
            {
                var s = _slots[i].State;
                if (s == null)
                    continue;
                // Scene lanes are named "TrafficLane.<lanelet id>" by AWSIM's LaneletLoader.
                var lanes = string.Join(", ", s.FollowingLanes.Select(l => l.name.Substring(l.name.LastIndexOf('.') + 1)));
                json.Append(first ? "" : ", ")
                    .Append($"{{\"slot\": {i}, \"id\": {s.Vehicle.Id}, \"on\": {(_slots[i].On ? "true" : "false")}, \"lanes\": [{lanes}]}}");
                first = false;
            }
            _publisher.Publish(new std_msgs.msg.String { Data = json.Append("]}").ToString() });
        }

        /// <summary>Whether this NPC is driven by an app now (its NPC plan is then not what it will do).</summary>
        public bool Drives(uint npcId) => _slots != null && _slots.Any(x => x.On && x.State?.Vehicle != null && x.State.Vehicle.Id == npcId);
    }
}
