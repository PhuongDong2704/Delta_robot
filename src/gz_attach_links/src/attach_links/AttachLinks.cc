
#include <vector>
#include <sstream>
#include <string>

#include <ignition/plugin/Register.hh>
#include <ignition/transport/Node.hh>

#include <sdf/Element.hh>

#include <ignition/gazebo/components/DetachableJoint.hh>
#include "ignition/gazebo/components/Link.hh"
#include "ignition/gazebo/components/Model.hh"
#include "ignition/gazebo/components/Name.hh"
#include "ignition/gazebo/components/ParentEntity.hh"
#include "ignition/gazebo/components/Pose.hh"
#include "ignition/gazebo/Model.hh"
#include "ignition/gazebo/Util.hh"

#include "AttachLinks.hh"

using namespace ignition;
using namespace gazebo;
using namespace IGNITION_GAZEBO_VERSION_NAMESPACE;
using namespace systems;

/////////////////////////////////////////////////
void AttachLinks::Configure(const Entity &_entity,
               const std::shared_ptr<const sdf::Element> &_sdf,
               EntityComponentManager &_ecm,
               EventManager &/*_eventMgr*/)
{
  this->model = Model(_entity);
  if (!this->model.Valid(_ecm))
  {
    ignerr << "AttachLinks should be attached to a model entity. "
           << "Failed to initialize." << std::endl;
    return;
  }

  if (_sdf->HasElement("parent"))
  {
    const auto parentLinkPath = _sdf->Get<std::string>("parent");

    this->parentLinkEntity = this->FindLinkByPath(_ecm, _entity, parentLinkPath);
    if (kNullEntity == this->parentLinkEntity)
    {
      ignerr << "Link with path " << parentLinkPath
             << " not found in model " << this->model.Name(_ecm)
             << ". Make sure the parameter 'parent' has the "
             << "correct value. Failed to initialize.\n";
      return;
    }
  }
  else
  {
    ignerr << "'parent' is a required parameter for AttachLinks. "
              "Failed to initialize.\n";
    return;
  }

  if (_sdf->HasElement("child"))
  {
    const auto childLinkPath = _sdf->Get<std::string>("child");
    this->childLinkEntity = this->FindLinkByPath(_ecm, _entity, childLinkPath);
    if (kNullEntity == this->childLinkEntity)
    {
      ignerr << "Link with path " << childLinkPath
             << " not found in model " << this->model.Name(_ecm)
             << ". Make sure the parameter 'child' has the "
             << "correct value. Failed to initialize.\n";
      return;
    }
  }
  else
  {
    ignerr << "'child' is a required parameter for AttachLinks."
              "Failed to initialize.\n";
    return;
  }

  this->fixed_joint = _ecm.CreateEntity();
  _ecm.CreateComponent(
      this->fixed_joint,
      components::DetachableJoint({this->parentLinkEntity,
                                   this->childLinkEntity, "fixed"}));

  this->validConfig = true;
}

//////////////////////////////////////////////////
void AttachLinks::PreUpdate(
  const UpdateInfo &/*_info*/,
  EntityComponentManager &_ecm)
{

}

IGNITION_ADD_PLUGIN(AttachLinks,
                    System,
                    AttachLinks::ISystemConfigure,
                    AttachLinks::ISystemPreUpdate)

//////////////////////////////////////////////////
Entity AttachLinks::FindLinkByPath(
  EntityComponentManager &_ecm,
  const Entity _modelEntity,
  const std::string &_path)
{
  size_t pos = _path.find("::");
  if (pos == std::string::npos)
  {
    Model modelObj(_modelEntity);
    return modelObj.LinkByName(_ecm, _path);
  }

  std::string firstPart = _path.substr(0, pos);
  std::string remainingPath = _path.substr(pos + 2);

  Model parentModel(_modelEntity);
  Entity submodelEntity = kNullEntity;

  _ecm.Each<components::Model, components::Name, components::ParentEntity>(
    [&](const Entity &_entity,
        const components::Model *,
        const components::Name *_name,
        const components::ParentEntity *_parent) -> bool
    {
      if (_parent->Data() == _modelEntity && _name->Data() == firstPart)
      {
        submodelEntity = _entity;
        return false;
      }
      return true;
    });

  if (submodelEntity == kNullEntity)
  {
    ignerr << "Submodel '" << firstPart << "' not found in model path '"
           << _path << "'." << std::endl;
    return kNullEntity;
  }

  pos = remainingPath.find("::");
  if (pos == std::string::npos)
  {
    Model submodel(submodelEntity);
    return submodel.LinkByName(_ecm, remainingPath);
  }
  else
  {
    return FindLinkByPath(_ecm, submodelEntity, remainingPath);
  }
}

IGNITION_ADD_PLUGIN_ALIAS(AttachLinks,
  "ignition::gazebo::systems::AttachLinks")
