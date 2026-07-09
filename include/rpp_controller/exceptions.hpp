#ifndef RPP_CONTROLLER__EXCEPTIONS_HPP_
#define RPP_CONTROLLER__EXCEPTIONS_HPP_

#include <stdexcept>
#include <string>

namespace rpp_controller
{

class ControllerException : public std::runtime_error
{
public:
  explicit ControllerException(const std::string & msg)
  : std::runtime_error(msg) {}
};

class ControllerTFError : public ControllerException
{
public:
  explicit ControllerTFError(const std::string & msg)
  : ControllerException(msg) {}
};

class NoValidControl : public ControllerException
{
public:
  explicit NoValidControl(const std::string & msg)
  : ControllerException(msg) {}
};

}  // namespace rpp_controller

#endif  // RPP_CONTROLLER__EXCEPTIONS_HPP_
