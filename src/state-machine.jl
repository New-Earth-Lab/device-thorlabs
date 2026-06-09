using LinearAlgebra
using PythonCall
using LibSerialPort

const DType = Float32

global Thorlabs

function __init__()
    global Thorlabs
    Thorlabs = pyimport("pylablib.devices.Thorlabs")
end



# linstage_1 = Thorlabs.KinesisMotor(usbname_from_serno("27261006"))


# need a moving state
# it needs to poll to find out its done, if in moving state

# These are our variables for the service plus a state machine context to keep
# track of our current state.
Base.@kwdef mutable struct StageHSM <: Hsm.AbstractStateMachine
    # This tracks the state of the block
    context::Hsm.StateMachineContext=Hsm.StateMachineContext()

    ###### These are our set-able variables
    serialno::String=""
    jogstepsize::Int=0


    position::Float64=0.0
    device_obj::Union{Nothing,Py}=nothing
    

end

# These variables are the externally visible state 
# that will be reported to any listeners when requested.
function RTCBlock.statevariables(sm::StageHSM)
    state =  (;
        sm.serialno,
        sm.jogstepsize,
        sm.position
    )

    return state
end

const sm = StageHSM()

include("generic-device-state-machine.jl")


Hsm.add_state!(sm, name = :NotHomed, ancestor=:Connected)
Hsm.add_state!(sm, name = :Homing, ancestor=:NotHomed)

Hsm.add_state!(sm, name = :Homed, ancestor=:Connected)
Hsm.add_state!(sm, name = :AtPosition, ancestor=:Homed)
Hsm.add_state!(sm, name = :Moving, ancestor=:Homed)


Hsm.on_initial!(sm, :Waiting) do 

    if haskey(ENV, "THORLABS_DEFAULT_SERIALNO")
        sm.serialno = ENV["THORLABS_DEFAULT_SERIALNO"]
    end

    return 
end


# Receive properties
Hsm.on_event!(sm, :Top, :serialno) do payload
    event_info = EventMessage(payload, initialize=false)
    if event_info.format == SpidersMessageEncoding.ValueFormatNumber
        arg = getargument(Float64, event_info)
        sm.serialno = string(convert(Int, arg))
    else
        sm.serialno = getargument(String, event_info)
    end
    return Hsm.Handled
end


# Receive properties
Hsm.on_event!(sm, :Connected, :jogstepsize) do payload
    event_info = EventMessage(payload, initialize=false)
    arg = getargument(Float64, event_info)

    sm.device_obj.setup_jog(mode="step", step_size=round(Int, arg), min_velocity=0.0, acceleration=51339.156925678246, max_velocity=95957.36861228943, stop_mode="profiled")

    return Hsm.Handled
end


Hsm.on_event!(sm, :Waiting, :Connect) do payload

    # Note: Interbus.jl closes the serial port when we close the bus. We don't need to
    # clean it up ourselves
    local device_obj
    # Find the serial port name matching this serial numbre
    matching_port_name = nothing
    for portname in get_port_list()
        sp = SerialPort(portname)
        if LibSerialPort.sp_get_port_usb_serial(sp) == sm.serialno
            matching_port_name = portname
            break
        end
    end

    if isnothing(matching_port_name)
        @error "Could not find serial port with matching serial number. Is the harware connected and powered on?"
        Hsm.transition!(sm, :Error)
        return Hsm.Handled
    end
       


    try
        device_obj = Thorlabs.KinesisMotor(matching_port_name)
    catch err
        if err isa InterruptException
            rethrow(err)
        end
        @error "Could not connect to Thorlabs device" exception=(err,catch_backtrace())
        Hsm.transition!(sm, :Error)
        return Hsm.Handled
    end

    sm.device_obj = device_obj

    Hsm.transition!(sm, :Connected)
    return Hsm.Handled
end


Hsm.on_initial!(sm, :Connected) do 

    sm.jogstepsize = pyconvert(Int, sm.device_obj.get_jog_parameters().step_size)

    if pyconvert(Bool, sm.device_obj.is_homed())
        Hsm.transition!(sm, :Homed)
    else
        Hsm.transition!(sm, :NotHomed)
    end

    push!(event_queue, :StatusRequest)


    return 
end


Hsm.on_initial!(sm, :Homed) do 

    sm.position = pyconvert(Int, sm.device_obj.get_position())
    Hsm.transition!(sm, :AtPosition)

    push!(event_queue, :StatusRequest)

    return 
end


########################
# Homing:

# can re-home as long as it's not already moving or homing
Hsm.on_event!(sm, :Moving, :Home) do payload
    # can't home while moving
    return Hsm.Handled
end
Hsm.on_event!(sm, :Connected, :Home) do payload
    sm.device_obj.home(sync=false)
    # Don't transition to the homing state, let our device polling pick up that we are now homing
    # Hsm.transition!(sm, :Homing)
    return Hsm.Handled
end

###################
# External events: homing status and moving status
Hsm.on_event!(sm, :Connected, :NotHomed) do payload
    Hsm.transition!(sm, :NotHomed)
    return Hsm.Handled
end
Hsm.on_event!(sm, :Connected, :Homed) do payload
    Hsm.transition!(sm, :Homed)
    return Hsm.Handled
end
# Do nothing if already
Hsm.on_event!(sm, :Homed, :Homed) do payload
    return Hsm.Handled
end


Hsm.on_event!(sm, :Connected, :Homing) do payload
    Hsm.transition!(sm, :Homing)
    return Hsm.Handled
end
Hsm.on_event!(sm, :Homing, :NotHoming) do payload
    # Should we do anything here at all?
    # Hsm.transition!(sm, :Homed)
    return Hsm.Handled
end



Hsm.on_event!(sm, :Homed, :NotMoving) do payload
    Hsm.transition!(sm, :AtPosition)
    return Hsm.Handled
end
Hsm.on_event!(sm, :Homed, :Moving) do payload
    Hsm.transition!(sm, :Moving)
    return Hsm.Handled
end


#####################
# Jogging
Hsm.on_event!(sm, :Connected, :Jog) do payload
    event_info = EventMessage(payload, initialize=false)
    jog_direction = getargument(Float64, event_info) > 0
    jog_direction_str = jog_direction ? "+" : "-"
    sm.device_obj.jog(jog_direction_str, kind="builtin")
    return Hsm.Handled
end
# Can't allow jogs while homing or moving
Hsm.on_event!(sm, :Homing, :Jog) do payload
    return Hsm.Handled
end
Hsm.on_event!(sm, :Moving, :Jog) do payload
    return Hsm.Handled
end

############################################3
# Stop moving

# We can always do stop, but if we do stop while moving, go back to AtPosition
Hsm.on_event!(sm, :Moving, :Stop) do payload
    sm.device_obj.stop()
    return Hsm.Handled
end
Hsm.on_event!(sm, :Homing, :Stop) do payload
    @warn "Can't stop while homing"
    return Hsm.Handled
end
Hsm.on_event!(sm, :Connected, :Stop) do payload
    sm.device_obj.stop()
    return Hsm.Handled
end


############################################3
# Moving

# We can always do stop, but if we do stop while moving, go back to AtPosition
Hsm.on_event!(sm, :Homed, :position) do payload
    event_info = EventMessage(payload, initialize=false)
    position = getargument(Float64, event_info)
    sm.device_obj.move_to(position)
    return Hsm.Handled
end




Hsm.on_exit!(sm, :Connected) do
    if !isnothing(sm.device_obj)
        sm.device_obj.close()
        sm.device_obj = nothing
    end
    return
end
