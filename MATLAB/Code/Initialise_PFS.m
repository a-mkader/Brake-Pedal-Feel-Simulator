%% 
%% Initialise_PFS.m
% One-time workspace setup for ESP32 <-> Simulink serial protocol
% - Creates ExportedGlobal Simulink.Parameters I can toggle from the model
% - Defines protocol constants/opcodes
% - Provides helpers that build fixed-size (11x1) uint8 serial frames
% - Prebuilds a few example frames
% - Loads last saved loadcell calibration (tare/slope) if present

%% ========= Simulink knobs I want as ExportedGlobal (all single) =========
degCmd       = Simulink.Parameter(single(0));  degCmd.CoderInfo.StorageClass = 'ExportedGlobal';
doTare       = Simulink.Parameter(single(0));  doTare.CoderInfo.StorageClass = 'ExportedGlobal';
doCal        = Simulink.Parameter(single(0));  doCal.CoderInfo.StorageClass  = 'ExportedGlobal';
doClr        = Simulink.Parameter(single(0));  doClr.CoderInfo.StorageClass  = 'ExportedGlobal';
knownWeight  = Simulink.Parameter(single(0));  knownWeight.CoderInfo.StorageClass = 'ExportedGlobal';

%% ======================= Protocol constants (uint8) ======================
% Frame = [0xAA][OPC][LEN][payload (LEN bytes)][0x0D][0x0A] + padding to 11 bytes
AA  = uint8(170);
CR  = uint8(13);
LF  = uint8(10);
PAD = uint8(0);

% Opcodes
OPC_POS  = uint8(1);   % set target position (payload = single degrees)
OPC_TARE = uint8(16);  % tare (no payload)
OPC_CAL  = uint8(17);  % calibrate (payload = single knownUnits)
OPC_CLR  = uint8(18);  % clear calibration (no payload)

%% ===================== Frame builder helpers (11x1) =====================
% I always send exactly 11 bytes so the Serial Send block stays fixed-size.

% Position command: payload is a single (4B) degrees
makePos = @(degSingle) [ ...
    AA, OPC_POS, uint8(4), ...                       % header
    typecast(single(degSingle),'uint8'), ...         % 4 payload bytes (LE)
    CR, LF, ...                                      % terminator
    PAD, PAD ...                                     % pad to 11 bytes
    ].';                                             % column vector (11x1)

% Calibrate: payload is a single (4B) known units (kg or N – my choice)
makeCal = @(unitsSingle) [ ...
    AA, OPC_CAL, uint8(4), ...
    typecast(single(unitsSingle),'uint8'), ...
    CR, LF, ...
    PAD, PAD ...
    ].';

% Tare: no payload (needs 6 PAD to reach 11)
makeTare = [ ...
    AA, OPC_TARE, uint8(0), ...
    CR, LF, ...
    PAD, PAD, PAD, PAD, PAD, PAD ...
    ].';

% Clear calibration: no payload (also 6 PAD)
makeClr  = [ ...
    AA, OPC_CLR,  uint8(0), ...
    CR, LF, ...
    PAD, PAD, PAD, PAD, PAD, PAD ...
    ].';

%% ============================ Sanity checks =============================
% (Cheap guard rails so I don't shoot myself in the foot later.)
assert(isequal(size(makePos(0)),  [11 1]), 'makePos must return 11x1.');
assert(isequal(size(makeCal(0)),  [11 1]), 'makeCal must return 11x1.');
assert(isequal(size(makeTare),    [11 1]), 'makeTare must be 11x1.');
assert(isequal(size(makeClr),     [11 1]), 'makeClr must be 11x1.');

%% ========================== Prebuilt example frames =====================
FRAME_POS_0   = makePos(single(0));
FRAME_POS_10  = makePos(single(10));

KNOWN_UNITS   = single(50);      % <- my go-to calibration weight (edit as needed)
CAL_FRAME     = makeCal(KNOWN_UNITS);
TARE_FRAME    = makeTare;
CLR_FRAME     = makeClr;

%% ========== Load last saved calibration into init constants (single) =====
% These feed the MATLAB Function block inputs `tareInit` and `slopeInit`.
tareV_init = single(0);
slope_init = single(0);
if exist('lc_cal.mat','file')
  S = load('lc_cal.mat');
  if isfield(S,'tareV'), tareV_init = single(S.tareV); end
  if isfield(S,'slope'), slope_init = single(S.slope); end
end
assignin('base','tareV_init',tareV_init);
assignin('base','slope_init',slope_init);

% At this point `tareV_init` and `slope_init` are in the base workspace,
% so Constant blocks can point at them directly.
