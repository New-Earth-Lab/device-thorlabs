module ThorlabsStage
using Hsm
using Aeron
using RTCBlock
using StaticStrings
using SpidersMessageEncoding

aeron_ctx::AeronContext = AeronContext()
const event_queue::Channel{Symbol} = Channel{Symbol}(10)
const last_poll = Ref(time())

include("state-machine.jl")

function main(ARGS=[])
    global aeron_ctx = AeronContext()


    poll_callback = function()
        # Poll hardware peioridically and push events into the state machine event queue
        # for processing
        sleep(0.05)
        ismoving = pyconvert(Bool, sm.device_obj.is_moving())
        sleep(0.05)
        ishomed  = pyconvert(Bool, sm.device_obj.is_homed())
        sleep(0.05)
        ishoming = pyconvert(Bool, sm.device_obj.is_homing())

        if ishomed
            push!(event_queue, :Homed)
        else
            push!(event_queue, :NotHomed)
        end

        if ishoming
            push!(event_queue, :Homing)
        else
            push!(event_queue, :NotHoming)
        end

        if ismoving
            push!(event_queue, :Moving)
        else
            push!(event_queue, :NotMoving)
        end

        sleep(0.05)
        sm.position = pyconvert(Int, sm.device_obj.get_position())
        return
    end


    RTCBlock.serve(sm, event_queue, aeron=aeron_ctx, ) do 
        if time()-last_poll[] > 1.0
            if !isnothing(sm.device_obj)
                @noinline poll_callback()
            end
            push!(event_queue, :StatusRequest)
            last_poll[] = time()
        else
            sleep(0.01)
        end
    end
end

end
