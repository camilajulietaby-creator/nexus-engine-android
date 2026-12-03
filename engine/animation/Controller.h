#pragma once
// AnimationController (Stage 7): reusable DATA describing parameters, blend trees, layers and state machines. It holds no runtime state, so
// one controller (and one clip library) is shared by any number of Animator instances / characters. Clips are referenced by NAME.
//   states      Idle, Walk, Run, Jump, Fall, Attack, Hit, Death, Reload ... (anything: see makeHumanoidController for the standard set)
//   transitions from a state (or from "any state", from=-1) with AND-ed conditions, optional exit time, cross-fade duration, interruption
//   blend trees 1D (speed), 2D cartesian / directional (strafe), direct (per-child weight parameters), nested
//   layers      override or additive, bone mask (upper / lower body, one arm ...), weight (optionally driven by a parameter)
#include "AnimationClip.h"
#include "../core/Json.h"
namespace nx::anim {
enum class ParamType:uint8_t { Float, Int, Bool, Trigger };
struct ParamDef { std::string name; ParamType type=ParamType::Float; float def=0; };
enum class CondOp:uint8_t { Greater, Less, GreaterEq, LessEq, Equal, NotEqual, IsTrue, IsFalse, Trigger };
struct Condition { std::string param; CondOp op=CondOp::IsTrue; float value=0; };
struct V2 { float x=0,y=0; };

struct Motion { std::string clip; int blendTree=-1;                    // exactly one is used: blendTree>=0 wins over clip
                bool isTree()const{ return blendTree>=0; } bool empty()const{ return blendTree<0&&clip.empty(); } };
enum class BlendType:uint8_t { Simple1D, Freeform2DCartesian, Freeform2DDirectional, Direct };
const char* toString(BlendType);
struct BlendChild { Motion motion; float threshold=0; V2 pos{}; float timeScale=1; std::string directParam; };
struct BlendTree { std::string name; BlendType type=BlendType::Simple1D; std::string paramX, paramY; std::vector<BlendChild> children; bool normalizeDirect=true; };
// Normalised weights of the children for the given parameter values (sum = 1 unless there are no children). Pure function, unit tested.
void blendWeights(const BlendTree& t,float x,float y,const std::vector<float>* directValues,std::vector<float>& out);

enum class StateLoop:uint8_t { FromClip, Loop, Once, PingPong };
struct State { std::string name, tag; Motion motion; float speed=1; std::string speedParam; StateLoop loop=StateLoop::FromClip;
               float layerWeight=1.f; };   // layerWeight: multiplies the layer weight while this state is active (0 = layer transparent, cross-faded)
struct Transition {
  int from=-1, to=0;                       // from == -1: any state
  std::vector<Condition> conditions;
  bool hasExitTime=false; float exitTime=1.f;   // normalised phase of the source state (cycle fraction) at/after which the transition may fire
  float duration=0.2f;                     // seconds of cross-fade (0 = hard cut)
  float offset=0.f;                        // normalised phase at which the target state starts
  bool canInterrupt=false;                 // a later transition may interrupt this one while it blends (the blended pose is frozen as the source)
  bool toSelf=false;                       // any-state transitions: allowed when the source is already the target state
};
enum class LayerBlend:uint8_t { Override, Additive };
struct MaskDef { std::vector<std::string> bones; bool includeChildren=true; bool invert=false; bool enabled()const{ return !bones.empty(); } };
struct Layer {
  std::string name; std::vector<State> states; std::vector<Transition> transitions; int defaultState=0;
  float weight=1.f; std::string weightParam; LayerBlend blend=LayerBlend::Override; MaskDef mask;
  int addState(const State& s){ states.push_back(s); return (int)states.size()-1; }
  int findState(const std::string& n)const{ for(size_t i=0;i<states.size();i++) if(states[i].name==n) return (int)i; return -1; }
};
struct AnimationController {
  std::string name; std::vector<ParamDef> params; std::vector<BlendTree> trees; std::vector<Layer> layers;
  std::string rootMotionBone;              // empty = first root bone
  int addParam(const std::string& n,ParamType t,float def=0);
  int findParam(const std::string& n)const;
  int addTree(const BlendTree& t){ trees.push_back(t); return (int)trees.size()-1; }
  Layer& addLayer(const std::string& n){ layers.push_back({}); layers.back().name=n; return layers.back(); }
  int findLayer(const std::string& n)const;
  // Structural validation: parameter references, state/transition indices, tree indices (no cycles), clip names against `clipNames` (optional).
  bool validate(std::string* err=nullptr,const std::vector<std::string>* clipNames=nullptr)const;
  Json toJson()const; static bool fromJson(const Json& j,AnimationController& out,std::string* err=nullptr);
  bool save(const std::string& path,std::string* err=nullptr)const; static bool load(const std::string& path,AnimationController& out,std::string* err=nullptr);
};
// Standard humanoid / creature set. Parameters: Speed(float) Grounded(bool, default true) VerticalSpeed(float) Jump Attack Hit Death Reload (triggers).
// States: Locomotion (1D tree Idle@0, Walk@walkSpeed, Run@runSpeed) Jump Fall Attack Hit Death Reload. Clip names are the defaults below.
struct HumanoidClipNames { std::string idle="Idle", walk="Walk", run="Run", jump="Jump", fall="Fall", attack="Attack", hit="Hit", death="Death", reload="Reload"; };
AnimationController makeHumanoidController(const HumanoidClipNames& n={},float walkSpeed=1.5f,float runSpeed=4.f);
// Adds an upper-body layer (override, masked to `maskBones` + children) with states Empty / Shoot / Reload driven by the bool `Shoot` and trigger `Reload`
// (walk while shooting: the legs keep the base layer, the arms play the shoot clip).
Layer& addUpperBodyLayer(AnimationController& c,const std::vector<std::string>& maskBones,const std::string& shootClip="Shoot",const std::string& reloadClip="ReloadUpper");
}
