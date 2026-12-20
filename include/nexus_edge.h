/**
 * @file nexus_edge.h
 * @brief NexusOS Industrial — Deterministic Edge Runtime Pure C-ABI Public Header.
 *
 * Exposes a zero-allocation, real-time C11/C++20 edge runtime over a pure C-ABI
 * boundary for heterogeneous AMR/AGV controllers, Python ctypes harnesses, and
 * industrial IPCs.
 */

#ifndef NEXUS_EDGE_H
#define NEXUS_EDGE_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Cross-platform shared library symbol visibility */
#if defined(NEXUS_STATIC)
  #define NEXUS_API
#elif defined(_WIN32) || defined(_WIN64)
  #if defined(NEXUS_EXPORTS)
    #define NEXUS_API __declspec(dllexport)
  #else
    #define NEXUS_API __declspec(dllimport)
  #endif
#else
  #if defined(__GNUC__) && __GNUC__ >= 4
    #define NEXUS_API __attribute__((visibility("default")))
  #else
    #define NEXUS_API
  #endif
#endif

#define NEXUS_PACKET_MAGIC         0x4E584531u /* "NXE1" */
#define NEXUS_MAX_ENTITIES         256u
#define NEXUS_MAX_ZONES            64u
#define NEXUS_BLACKOUT_THRESH_NS   150000000ULL /* 150 ms graceful degradation threshold */

/* State flags bitmask in NexusSpatialIntentPacket.state_flags */
#define NEXUS_FLAG_LOADED          (1u << 0)
#define NEXUS_FLAG_YIELDING        (1u << 1)
#define NEXUS_FLAG_BLACKOUT_DR     (1u << 2)
#define NEXUS_FLAG_ESTOP           (1u << 3)
#define NEXUS_FLAG_DOOR_REQ        (1u << 4)
#define NEXUS_FLAG_RESERVE_HELD    (1u << 5)

/* Return status codes */
typedef enum NexusStatus {
    NEXUS_OK = 0,
    NEXUS_ERR_INVALID_ARG = -1,
    NEXUS_ERR_NOT_INITIALIZED = -2,
    NEXUS_ERR_CAPACITY_FULL = -3,
    NEXUS_ERR_CRC_MISMATCH = -4,
    NEXUS_ERR_MAGIC_MISMATCH = -5,
    NEXUS_ERR_NOT_FOUND = -6
} NexusStatus;

/* Reservation decision codes */
typedef enum NexusReservationDecision {
    NEXUS_RESERVE_DENIED_YIELD = 0,
    NEXUS_RESERVE_GRANTED = 1,
    NEXUS_RESERVE_GRANTED_REROUTE = 2
} NexusReservationDecision;

/* Vendor type identifiers for mixed-vendor fleets */
typedef enum NexusVendorType {
    NEXUS_VENDOR_GENERIC = 0,
    NEXUS_VENDOR_MIR_250 = 1,
    NEXUS_VENDOR_LOCUS_ORIGIN = 2,
    NEXUS_VENDOR_OTTO_100 = 3,
    NEXUS_VENDOR_FETCH_FREIGHT = 4
} NexusVendorType;

/**
 * @brief Fixed 64-byte UDP multicast Spatial Intent Packet.
 *
 * Strictly packed / naturally aligned to exactly 64 bytes with IEEE 802.3 CRC32
 * over bytes [0..59] and monotonic sequence ID for out-of-order rejection.
 */
#if defined(_MSC_VER)
#pragma pack(push, 1)
#endif
typedef struct NexusSpatialIntentPacket {
    uint32_t magic_header;           /* 0..3:   0x4E584531 ('NXE1') */
    uint32_t robot_id;               /* 4..7:   Numeric robot identifier */
    uint64_t monotonic_timestamp_ns; /* 8..15:  Sender monotonic clock (ns) */
    float    pos[3];                 /* 16..27: World pose (x, y, z) [m] */
    float    vel[3];                 /* 28..39: World velocity (vx, vy, vz) [m/s] */
    float    yaw;                    /* 40..43: Heading yaw [rad] */
    uint16_t current_zone_id;        /* 44..45: Currently occupied zone */
    uint16_t next_zone_id;           /* 46..47: Requested next narrow-aisle zone */
    uint8_t  priority;               /* 48:     Task priority (higher wins) */
    uint8_t  state_flags;            /* 49:     Bitmask (NEXUS_FLAG_*) */
    uint8_t  battery_pct;            /* 50:     Battery SoC 0..100 (lower wins tie) */
    uint8_t  fault_code;             /* 51:     0 = nominal */
    uint32_t seq_id;                 /* 52..55: Monotonic packet sequence ID */
    uint32_t flags_ext;              /* 56..59: Vendor & half-extent metadata */
    uint32_t crc32;                  /* 60..63: IEEE 802.3 CRC32 of bytes [0..59] */
}
#if defined(__GNUC__) || defined(__clang__)
__attribute__((packed))
#endif
NexusSpatialIntentPacket;
#if defined(_MSC_VER)
#pragma pack(pop)
#endif

#ifdef __cplusplus
static_assert(sizeof(NexusSpatialIntentPacket) == 64, "NexusSpatialIntentPacket must be exactly 64 bytes");
#else
_Static_assert(sizeof(NexusSpatialIntentPacket) == 64, "NexusSpatialIntentPacket must be exactly 64 bytes");
#endif

/**
 * @brief Runtime initialization configuration.
 */
typedef struct NexusConfig {
    uint32_t local_robot_id;         /* 0 = fleet-wide coordinator/observer mode */
    uint16_t udp_port;               /* Default 42420 */
    uint8_t  enable_udp_transport;   /* 1 = bind multicast/loopback socket, 0 = in-memory */
    uint8_t  enable_shm_ring;        /* 1 = open POSIX/Win32 shared-memory ring */
    uint64_t blackout_threshold_ns;  /* Default 150,000,000 ns (150 ms) */
    float    safety_margin_m;        /* Extra OBB inflation margin [m], default 0.15 */
    float    dead_reckon_gain;       /* Envelope expansion per missed sec, default 1.35 */
    char     multicast_group[32];    /* Default "239.255.42.1" */
    char     shm_name[64];           /* Default "/nexus_edge_ring" */
} NexusConfig;

/**
 * @brief Robot pose, bounding volume, and operational metadata submitted per tick.
 */
typedef struct NexusRobotPose {
    uint32_t robot_id;
    char     robot_name[16];         /* Lexicographical ID for deterministic tie-break */
    float    pos[3];                 /* (x, y, z) meters */
    float    vel[3];                 /* (vx, vy, vz) m/s */
    float    yaw;                    /* radians */
    float    yaw_rate;               /* rad/s */
    float    half_extents[3];        /* OBB half-extents (half_len, half_wid, half_ht) [m] */
    uint16_t current_zone_id;
    uint16_t next_zone_id;
    uint8_t  priority;               /* Higher priority wins */
    uint8_t  battery_pct;            /* 0..100; lower battery wins tie-break */
    uint8_t  loaded;                 /* 1 = carrying payload (wins over unloaded) */
    uint8_t  vendor_type;            /* NexusVendorType */
    uint64_t packet_timestamp_ns;    /* Timestamp of last network update (0 = use runtime clock) */
} NexusRobotPose;

/**
 * @brief Output of nexus_query_reservation().
 */
typedef struct NexusReservationResult {
    uint8_t  decision;               /* NexusReservationDecision */
    uint8_t  blackout_degraded;      /* 1 if peer blackout >150ms expanded safety envelope */
    uint8_t  sat_conflict_detected;  /* 1 if 3D SAT predicts OBB overlap within horizon */
    uint8_t  cbs_reroute_suggested;  /* 1 if local CBS resolved via alternate passing zone */
    uint32_t winning_robot_id;       /* Robot holding the deterministic zone token */
    uint16_t granted_zone_id;        /* Zone assigned (requested or alternate passing bay) */
    uint16_t reserved_pad;
    float    recommended_speed_scale;/* [0.25 .. 1.0] smooth speed governor (never 0 on valid flow) */
    float    min_separation_m;       /* Nearest OBB surface distance to peers [m] */
    float    expanded_half_extents[3]; /* Effective OBB half-extents after dead-reckoning */
} NexusReservationResult;

/**
 * @brief Runtime telemetry & WCET performance counters.
 */
typedef struct NexusRuntimeMetrics {
    uint32_t active_entities;
    uint32_t active_blackouts;
    uint32_t sat_collisions_detected;
    uint32_t tiebreaks_resolved;
    uint32_t cbs_resolutions;
    uint64_t total_ticks;
    double   last_tick_us;
    double   max_tick_us;
    double   p99_tick_us;
    uint64_t arena_bytes_used;
    uint64_t arena_bytes_capacity;
} NexusRuntimeMetrics;

/* ---------------------------------------------------------------------------
 * Core C-ABI Lifecycle & Control Functions
 * --------------------------------------------------------------------------- */

/**
 * @brief Initialize the Nexus-Edge runtime and pre-allocate arena/slab pools.
 * @param config Optional configuration (pass NULL for industrial defaults).
 */
NEXUS_API int32_t nexus_init(const NexusConfig* config);

/**
 * @brief Advance deterministic edge runtime by dt seconds (WCET < 1ms for 50 entities).
 * Runs 3D SAT collision checks, 150ms blackout dead-reckoning envelope expansion,
 * deterministic zone tie-breaking, and local CBS intersection resolution.
 */
NEXUS_API int32_t nexus_tick(double dt);

/**
 * @brief Submit or update a robot's pose, velocity, OBB bounds, and zone intent.
 */
NEXUS_API int32_t nexus_submit_pose(const NexusRobotPose* pose);

/**
 * @brief Query deterministic right-of-way reservation and speed modulation for a robot.
 */
NEXUS_API int32_t nexus_query_reservation(
    uint32_t robot_id,
    uint16_t zone_id,
    NexusReservationResult* out_result
);

/**
 * @brief Shut down the edge runtime, close transports/SHM, and release arena memory.
 */
NEXUS_API void nexus_shutdown(void);

/* ---------------------------------------------------------------------------
 * Packet, Diagnostic & Helper C-ABI Functions
 * --------------------------------------------------------------------------- */

/**
 * @brief Ingest a received 64-byte Spatial Intent Packet after verifying magic & CRC32.
 */
NEXUS_API int32_t nexus_submit_packet(
    const NexusSpatialIntentPacket* pkt,
    uint64_t rx_timestamp_ns
);

/**
 * @brief Build and sign a 64-byte Spatial Intent Packet with IEEE 802.3 CRC32.
 */
NEXUS_API int32_t nexus_build_packet(
    const NexusRobotPose* pose,
    uint32_t seq_id,
    uint8_t state_flags,
    uint8_t fault_code,
    NexusSpatialIntentPacket* out_pkt
);

/**
 * @brief Verify magic header and IEEE 802.3 CRC32 of a 64-byte packet.
 */
NEXUS_API int32_t nexus_verify_packet(const NexusSpatialIntentPacket* pkt);

/**
 * @brief Query current runtime metrics (entity count, WCET/P99 latency, arena usage).
 */
NEXUS_API int32_t nexus_get_metrics(NexusRuntimeMetrics* out_metrics);

/**
 * @brief Direct 3D SAT OBB overlap test exposed over C-ABI.
 * @return 1 if OBBs overlap, 0 if separated, <0 on invalid arg.
 */
NEXUS_API int32_t nexus_check_obb_collision(
    const float pos_a[3], float yaw_a, const float half_a[3],
    const float pos_b[3], float yaw_b, const float half_b[3],
    float* out_penetration_depth
);

/**
 * @brief Direct deterministic tie-breaker comparison exposed over C-ABI.
 * @return 1 if A wins over B, -1 if B wins over A, 0 if identical.
 */
NEXUS_API int32_t nexus_resolve_tiebreak(
    uint8_t prio_a, uint8_t bat_a, uint8_t loaded_a, const char* id_a,
    uint8_t prio_b, uint8_t bat_b, uint8_t loaded_b, const char* id_b
);

#ifdef __cplusplus
}
#endif

#endif /* NEXUS_EDGE_H */
