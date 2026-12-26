#include "stdafx.h"
#include "vr_interface.h"
#include "utilities/Logs.h"

vr_interface::~vr_interface() = default;

bool vr_interface_factory::register_backend(const std::string &backend, vr_interface_factory::create_method func)
{
    backends[backend] = std::move(func);
    return true;
}

std::unique_ptr<vr_interface> vr_interface_factory::create(const std::string &backend)
{
    if (auto it = backends.find(backend); it != backends.end())
        return it->second();

    ErrorLog("vr backend \"" + backend + "\" not found!");
    return nullptr;
}

vr_interface_factory *vr_interface_factory::get_instance()
{
    static vr_interface_factory factory;
    return &factory;
}
