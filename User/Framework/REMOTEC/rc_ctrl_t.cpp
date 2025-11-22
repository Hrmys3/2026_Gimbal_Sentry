//
// Created by Hrmys3 on 2025/11/22.
//

#include "rc_ctrl_t.h"

#ifdef OTHER

// RC 访问接口
RC_Ctrl_t::RC& RC_Ctrl_t::Get_RC()
{
    return rc;
}

// Mouse 访问接口
RC_Ctrl_t::Mouse& RC_Ctrl_t::Get_Mouse()
{
    return mouse;
}

// Key 访问接口
RC_Ctrl_t::Key& RC_Ctrl_t::Get_Key()
{
    return key;
}

#endif