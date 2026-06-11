
#ifndef GZ_SIM_SYSTEMS_ATTACHLINKS_HH_
#define GZ_SIM_SYSTEMS_ATTACHLINKS_HH_

#include <memory>
#include <string>

#include "ignition/gazebo/Model.hh"
#include "ignition/gazebo/System.hh"

namespace ignition
{
namespace gazebo
{
inline namespace IGNITION_GAZEBO_VERSION_NAMESPACE {
namespace systems
{
  /// \brief A system that initially attaches two links via a fixed joint
  ///
  /// ## System Parameters
  ///
  /// - `<parent>`: Name of the link that will be considered the parent.
  ///   Can use submodel notation in the form "sub_model::link" or
  ///   "sub_model::subsub_model::link" for nested submodels.
  ///
  /// - `<child>`: Name of the link that will be considered the child.
  ///   Can use submodel notation in the form "sub_model::link" or
  ///   "sub_model::subsub_model::link" for nested submodels.

  class AttachLinks
      : public System,
        public ISystemConfigure,
        public ISystemPreUpdate
  {
    /// Documentation inherited
    public: AttachLinks() = default;

    /// Documentation inherited
    public: void Configure(const Entity &_entity,
                           const std::shared_ptr<const sdf::Element> &_sdf,
                           EntityComponentManager &_ecm,
                           EventManager &_eventMgr) final;

    /// Documentation inherited
    public: void PreUpdate(
                const ignition::gazebo::UpdateInfo &_info,
                ignition::gazebo::EntityComponentManager &_ecm) final;

    /// \brief The model associated with this system.
    private: Model model;

    /// \brief the fixed joint that is created on spawn
    private: Entity fixed_joint;

    /// \brief Entity of attachment link in the parent model
    private: Entity parentLinkEntity{kNullEntity};

    /// \brief Entity of attachment link in the child model
    private: Entity childLinkEntity{kNullEntity};

    /// \brief Whether all parameters are valid and the system can proceed
    private: bool validConfig{false};

    /// \brief Helper function to find a link by path, supporting submodel notation
    /// \param[in] _ecm Entity component manager
    /// \param[in] _modelEntity Parent model entity
    /// \param[in] _path Path to the link in the form "model::submodel::link"
    /// \return Entity of the link, or kNullEntity if not found
    private: Entity FindLinkByPath(EntityComponentManager &_ecm,
                                  const Entity _modelEntity,
                                  const std::string &_path);
  };
  }
}
}
}

#endif
