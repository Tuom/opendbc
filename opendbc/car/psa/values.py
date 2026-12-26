from dataclasses import dataclass, field

from opendbc.car.structs import CarParams
from opendbc.car import Bus, CarSpecs, DbcDict, PlatformConfig, Platforms
from opendbc.car.lateral import AngleSteeringLimitsVM
from opendbc.car.docs_definitions import CarDocs, CarHarness, CarParts, SupportType
from opendbc.car.fw_query_definitions import FwQueryConfig, Request, StdQueries, p16, uds

from opendbc.sunnypilot.car.psa.values_ext import PSAFlagsSP

Ecu = CarParams.Ecu


class CarControllerParams:
  STEER_STEP = 5  # 20 Hz

  ANGLE_LIMITS: AngleSteeringLimitsVM = AngleSteeringLimitsVM(
    390, # deg
    MAX_LATERAL_ACCEL=3.0,  # m/s^2
    MAX_ANGLE_RATE=12.5,  # deg/frame, 250°/s
  )
  STEER_DRIVER_ALLOWANCE = 0.5  # Driver intervention threshold, Nm

  # Soft handover: reduce the EPS torque factor with driver torque, before the EPS releases at ~1.5-2 Nm
  TORQUE_FACTOR_MAX = 100
  TORQUE_FACTOR_MIN = 0  # test: does the EPS stay active (no release) at zero torque factor?
  TORQUE_FACTOR_ACTIVATION = 10  # the EPS does not activate with factor 0 (stays 2 <-> 1)
  TORQUE_FACTOR_DRIVER_BP = [0.9, 1.5]  # Nm
  TORQUE_FACTOR_DOWN = 25  # per frame, 100 -> 0 in 0.2 s
  TORQUE_FACTOR_UP = 5  # per frame, 0 -> 100 in 1 s


@dataclass
class PSACarDocs(CarDocs):
  package: str = "Adaptive Cruise Control (ACC) & Lane Assist"
  car_parts: CarParts = field(default_factory=CarParts.common([CarHarness.psa_a]))


@dataclass
class PSANonAccCarDocs(PSACarDocs):
  package: str = "No Adaptive Cruise Control (Non-ACC)"
  support_type: SupportType = SupportType.COMMUNITY
  support_link: str | None = "community"


@dataclass
class PSAPlatformConfig(PlatformConfig):
  dbc_dict: DbcDict = field(default_factory=lambda: {
    Bus.pt: 'psa_aee2010_r3',
  })


@dataclass
class PSANonAccPlatformConfig(PSAPlatformConfig):
  def init(self):
    self.sp_flags |= PSAFlagsSP.NON_ACC


class CAR(Platforms):
  PSA_PEUGEOT_208 = PSAPlatformConfig(
    [PSACarDocs("Peugeot 208 2019-25")],
    CarSpecs(wheelbase=2.54, steerRatio=17.6),
  )

  # port extensions
  PSA_CITROEN_BERLINGO_NON_ACC = PSANonAccPlatformConfig(
    [PSANonAccCarDocs("Citroen Berlingo Non-ACC 2025")],
    CarSpecs(wheelbase=2.785, steerRatio=17.6),
  )


# PSA ECUs respond on tx address - 0x20. The ZA zone (F080) holds the ECU part numbers.
PSA_DIAGNOSTIC_REQUEST = bytes([uds.SERVICE_TYPE.DIAGNOSTIC_SESSION_CONTROL, uds.SESSION_TYPE.DEFAULT])
PSA_DIAGNOSTIC_RESPONSE = bytes([uds.SERVICE_TYPE.DIAGNOSTIC_SESSION_CONTROL + 0x40, uds.SESSION_TYPE.DEFAULT])
PSA_ZA_REQUEST = bytes([uds.SERVICE_TYPE.READ_DATA_BY_IDENTIFIER]) + p16(0xF080)
PSA_ZA_RESPONSE = bytes([uds.SERVICE_TYPE.READ_DATA_BY_IDENTIFIER + 0x40]) + p16(0xF080)
PSA_RX_OFFSET = -0x20

FW_QUERY_CONFIG = FwQueryConfig(
  fw_version_regex=br"(?:\d{9}|\x98[\x00-\xff]{3}\x80[\x00-\xff]{17})",
  requests=[
    Request(
      [StdQueries.TESTER_PRESENT_REQUEST, StdQueries.UDS_VERSION_REQUEST],
      [StdQueries.TESTER_PRESENT_RESPONSE, StdQueries.UDS_VERSION_RESPONSE],
      bus=0,
      whitelist_ecus=[Ecu.fwdRadar],
    ),
    Request(
      [PSA_DIAGNOSTIC_REQUEST, PSA_ZA_REQUEST],
      [PSA_DIAGNOSTIC_RESPONSE, PSA_ZA_RESPONSE],
      rx_offset=PSA_RX_OFFSET,
      bus=0,
      obd_multiplexing=False,
      whitelist_ecus=[Ecu.eps],
    ),
  ],
)

DBC = CAR.create_dbc_map()
