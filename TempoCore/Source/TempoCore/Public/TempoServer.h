// Copyright Tempo Simulation, LLC. All Rights Reserved

#pragma once

#include <grpcpp/grpcpp.h>

#include "CoreMinimal.h"
#include "TempoCore.h"
#include "TempoServiceProvider.h"

template <class ResponseType>
using TResponseDelegate = TDelegate<void(const ResponseType&, grpc::Status)>;

/**
 * How a streaming RPC treats responses produced while a write to the client is still in
 * flight. gRPC permits one outstanding write per stream, so a client that reads slower than
 * the server produces forces a choice about the backlog. Both policies bound server memory;
 * unbounded buffering is never an option (a stalled reader would otherwise grow the backlog
 * by the full production rate — hundreds of MB/s for image streams — until out of memory).
 */
enum class EStreamDeliveryPolicy : uint8
{
	/**
	 * Keep only the newest undelivered response; older ones are discarded, counted, and
	 * reported in a throttled log. For perishable data — sensor frames, state snapshots —
	 * where a lagging client wants the freshest value, never a stale backlog. Per-stream
	 * memory is bounded by a single response.
	 */
	ConflateKeepLatest,

	/**
	 * Queue every response up to a fixed cap, then finish the stream with RESOURCE_EXHAUSTED
	 * once the queue drains. For sequences where every message matters (encoded video
	 * chunks, discrete events): silently dropping one would corrupt the stream, so a client
	 * that cannot keep up is disconnected loudly and may reconnect.
	 */
	ReliableCapped,
};

namespace grpc
{
	static const Status Status_OK;
}

template <class AsyncServiceType, class RequestType, class ResponseType, template <class> class ResponderType, class UserObjectType, bool Const>
struct TRequestHandler
{
	typedef AsyncServiceType HandlerServiceType;
	typedef RequestType HandlerRequestType;
	typedef ResponseType HandlerResponseType;
	typedef ResponderType<ResponseType> HandlerResponderType;
	typedef UserObjectType HandlerUserObjectType;

	typedef typename TMemFunPtrType<false, AsyncServiceType, void(grpc::ServerContext*, RequestType*, ResponderType<ResponseType>*, grpc::CompletionQueue*, grpc::ServerCompletionQueue*, void*)>::Type AcceptFuncType;
	typedef typename TMemFunPtrType<Const, UserObjectType, void(const RequestType&, const TResponseDelegate<ResponseType>&)>::Type HandleFuncType;

	TRequestHandler(AcceptFuncType AcceptFuncIn, HandleFuncType HandleFuncIn,
		EStreamDeliveryPolicy DeliveryPolicyIn = EStreamDeliveryPolicy::ReliableCapped)
		: AcceptFunc(AcceptFuncIn), HandleFunc(HandleFuncIn), DeliveryPolicy(DeliveryPolicyIn)
	{
		static_assert(std::is_base_of_v<grpc::Service, AsyncServiceType>);
	}

	/** Backlog policy for streaming responders. Meaningless for simple (unary) handlers,
	 *  whose single response never queues. */
	EStreamDeliveryPolicy GetDeliveryPolicy() const { return DeliveryPolicy; }

	void Init(AsyncServiceType* Service)
	{
		AcceptDelegate.BindRaw(Service, AcceptFunc);
	}

	void AcceptRequests(grpc::ServerContext* Context, RequestType* Request, ResponderType<ResponseType>* Responder, grpc::ServerCompletionQueue* CompletionQueue, void* Tag)
	{
		check(AcceptDelegate.IsBound());
		AcceptDelegate.Execute(Context, Request, Responder, CompletionQueue, CompletionQueue, Tag);
	}

	void HandleRequest(const RequestType& Request, const TResponseDelegate<ResponseType>& ResponseDelegate)
	{
		if (!HandleDelegate.ExecuteIfBound(Request, ResponseDelegate))
		{
			ResponseDelegate.ExecuteIfBound(ResponseType(), grpc::Status(grpc::UNAVAILABLE, "Service is not active"));
		}
	}

	void Activate(UserObjectType* UserObject)
	{
		if (!ensureAlwaysMsgf(!UserObject->HasAnyFlags(RF_ClassDefaultObject), TEXT("Activate called on CDO! Do not call ActivateService from RegisterServices.")))
		{
			return;
		}
		ensureAlwaysMsgf(!HandleDelegate.IsBound() || HandleDelegate.IsBoundToObject(UserObject), TEXT("Handle delegate was already bound to another object."));
		HandleDelegate.BindUObject(UserObject, HandleFunc);
		ActiveObject = UserObject;
	}

	void Deactivate()
	{
		HandleDelegate.Unbind();
		ActiveObject.Reset();
	}

	const FWeakObjectPtr& GetActiveObject() const
	{
		return ActiveObject;
	}

private:
	AcceptFuncType AcceptFunc;
	HandleFuncType HandleFunc;
	EStreamDeliveryPolicy DeliveryPolicy;
	TDelegate<void(const RequestType&, const TResponseDelegate<ResponseType>&)> HandleDelegate;
	TDelegate<void(grpc::ServerContext*, RequestType*, ResponderType<ResponseType>*, grpc::CompletionQueue*, grpc::ServerCompletionQueue*, void*)> AcceptDelegate;
	FWeakObjectPtr ActiveObject;
};

template <class ServiceType, class RequestType, class ResponseType, class UserObjectType, bool Const>
using TSimpleRequestHandler = TRequestHandler<ServiceType, RequestType, ResponseType, grpc::ServerAsyncResponseWriter, UserObjectType, Const>;

template <class ServiceType, class RequestType, class ResponseType, class UserObjectType, bool Const>
using TStreamingRequestHandler = TRequestHandler<ServiceType, RequestType, ResponseType, grpc::ServerAsyncWriter, UserObjectType, Const>;

template <class ServiceType, class RequestType, class ResponseType, class UserObjectType>
TSimpleRequestHandler<ServiceType, RequestType, ResponseType, UserObjectType, false>
SimpleRequestHandler(void(ServiceType::*AcceptFunc)(grpc::ServerContext*, RequestType*, grpc::ServerAsyncResponseWriter<ResponseType>*, grpc::CompletionQueue*, grpc::ServerCompletionQueue*, void*),
	void(UserObjectType::*HandleFunc)(const RequestType&, const TResponseDelegate<ResponseType>&))
{
	return TSimpleRequestHandler<ServiceType, RequestType, ResponseType, UserObjectType, false>(AcceptFunc, HandleFunc);
}

template <class ServiceType, class RequestType, class ResponseType, class UserObjectType>
TSimpleRequestHandler<ServiceType, RequestType, ResponseType, UserObjectType, true>
SimpleRequestHandler(void(ServiceType::*AcceptFunc)(grpc::ServerContext*, RequestType*, grpc::ServerAsyncResponseWriter<ResponseType>*, grpc::CompletionQueue*, grpc::ServerCompletionQueue*, void*),
	void(UserObjectType::*HandleFunc)(const RequestType&, const TResponseDelegate<ResponseType>&) const)
{
	return TSimpleRequestHandler<ServiceType, RequestType, ResponseType, UserObjectType, true>(AcceptFunc, HandleFunc);
}

template <class ServiceType, class RequestType, class ResponseType, class UserObjectType>
TStreamingRequestHandler<ServiceType, RequestType, ResponseType, UserObjectType, false>
StreamingRequestHandler(void(ServiceType::*AcceptFunc)(grpc::ServerContext*, RequestType*, grpc::ServerAsyncWriter<ResponseType>*, grpc::CompletionQueue*, grpc::ServerCompletionQueue*, void*),
	void(UserObjectType::*HandleFunc)(const RequestType&, const TResponseDelegate<ResponseType>&),
	EStreamDeliveryPolicy DeliveryPolicy = EStreamDeliveryPolicy::ReliableCapped)
{
	return TStreamingRequestHandler<ServiceType, RequestType, ResponseType, UserObjectType, false>(AcceptFunc, HandleFunc, DeliveryPolicy);
}

template <class ServiceType, class RequestType, class ResponseType, class UserObjectType>
TStreamingRequestHandler<ServiceType, RequestType, ResponseType, UserObjectType, true>
StreamingRequestHandler(void(ServiceType::*AcceptFunc)(grpc::ServerContext*, RequestType*, grpc::ServerAsyncWriter<ResponseType>*, grpc::CompletionQueue*, grpc::ServerCompletionQueue*, void*),
	void(UserObjectType::*HandleFunc)(const RequestType&, const TResponseDelegate<ResponseType>&) const,
	EStreamDeliveryPolicy DeliveryPolicy = EStreamDeliveryPolicy::ReliableCapped)
{
	return TStreamingRequestHandler<ServiceType, RequestType, ResponseType, UserObjectType, true>(AcceptFunc, HandleFunc, DeliveryPolicy);
}

/**
 * A request manager manages the lifecycle of one gRPC request.
 * This interface allows ownership by the FTempoServer without visibility into the concrete handler types.
 */
struct FRequestManager : TSharedFromThis<FRequestManager>
{
	virtual ~FRequestManager() = default;
	enum EState { UNINITIALIZED, REQUESTED, HANDLING, RESPONDING, FINISHING };
	virtual EState GetState() const = 0;
	virtual bool HasUnflushedWork() const = 0;

	/** Wall-clock seconds (FPlatformTime) when the current in-flight write began, or 0 when no
	 *  write is in flight / the manager type never reports it. Lets the server reap streams
	 *  whose client stopped consuming: an unconsumed write pins its serialized response —
	 *  frame-sized for sensor streams — until the client reads or disconnects. */
	virtual double GetRespondingSince() const { return 0.0; }

	/** Requests cancellation of this request's gRPC context. The pending operation completes
	 *  with ok=false on the completion queue, which tears the manager down through the normal
	 *  event path — safe to call at any point in the request lifecycle. */
	virtual void TryCancel() = 0;
	virtual void Init(grpc::ServerCompletionQueue* CompletionQueue) = 0;
	virtual void HandleAndRespond() = 0;
	virtual FRequestManager* Duplicate(int32 NewTag) const = 0;
	virtual const FName GetServiceName() const = 0;
	virtual void Activate(UObject* Object) = 0;
	virtual void Deactivate() = 0;
	virtual const FWeakObjectPtr& GetActiveObject() const = 0;
};

template <class HandlerType>
class TRequestManagerBase: public FRequestManager {
public:
	TRequestManagerBase(int32 TagIn, const FName& ServiceNameIn, const typename HandlerType::HandlerServiceType* ServiceIn, TSharedPtr<HandlerType> HandlerIn)
		: State(UNINITIALIZED), Tag(TagIn), Handler(HandlerIn), ServiceName(ServiceNameIn), Service(ServiceIn), Responder(&Context) {}

	virtual EState GetState() const override { return State; }

	virtual bool HasUnflushedWork() const override
	{
		// A write or finish is in flight — we must wait for the completion event.
		return State == FRequestManager::EState::RESPONDING || State == FRequestManager::EState::FINISHING;
	}

	virtual void Init(grpc::ServerCompletionQueue* CompletionQueue) override
	{
		check(State == UNINITIALIZED);
		Handler->AcceptRequests(&Context, &Request, &Responder, CompletionQueue, &Tag);
		State = REQUESTED;
	}

	virtual const FName GetServiceName() const override
	{
		return ServiceName;
	}

	virtual void Activate(UObject* Object) override
	{
		Handler->Activate(CastChecked<typename HandlerType::HandlerUserObjectType>(Object));
	}

	virtual void Deactivate() override
	{
		Handler->Deactivate();
		if (State == HANDLING)
		{
			Handler->HandleRequest(Request, ResponseDelegate);
		}
	}

	virtual const FWeakObjectPtr& GetActiveObject() const override
	{
		return Handler->GetActiveObject();
	}

	virtual void TryCancel() override
	{
		Context.TryCancel();
	}

protected:
	EState State;
	int32 Tag;
	const TSharedPtr<HandlerType> Handler;
	const FName ServiceName;
	const typename HandlerType::HandlerServiceType* Service;
	typename HandlerType::HandlerRequestType Request;
	grpc::ServerContext Context;
	typename HandlerType::HandlerResponderType Responder;
	TResponseDelegate<typename HandlerType::HandlerResponseType> ResponseDelegate;
};

template <class HandlerType>
class TRequestManager : public TRequestManagerBase<HandlerType>
{
	using TRequestManagerBase<HandlerType>::TRequestManagerBase;
};

template <class ServiceType, class RequestType, class ResponseType, class UserObjectType, bool Const>
class TRequestManager<TSimpleRequestHandler<ServiceType, RequestType, ResponseType, UserObjectType, Const>> :
	public TRequestManagerBase<TSimpleRequestHandler<ServiceType, RequestType, ResponseType, UserObjectType, Const>>
{
	using TRequestManagerBase<TSimpleRequestHandler<ServiceType, RequestType, ResponseType, UserObjectType, Const>>::TRequestManagerBase;
	using Base = TRequestManagerBase<TSimpleRequestHandler<ServiceType, RequestType, ResponseType, UserObjectType, Const>>;

public:
	virtual void HandleAndRespond() override
	{
		check(Base::State == FRequestManager::EState::REQUESTED);
		Base::ResponseDelegate = TResponseDelegate<ResponseType>::CreateSPLambda(static_cast<FRequestManager*>(this), [this](const ResponseType& Response, grpc::Status Result)
		{
			Base::State = FRequestManager::EState::FINISHING;
			Base::Responder.Finish(Response, Result, &(Base::Tag));
		});
		Base::State = FRequestManager::EState::HANDLING;
		Base::Handler->HandleRequest(Base::Request, Base::ResponseDelegate);
	}

	virtual FRequestManager* Duplicate(int32 NewTag) const override
	{
		return new TRequestManager(NewTag, Base::ServiceName, Base::Service, Base::Handler);
	}
};

template <class ServiceType, class RequestType, class ResponseType, class UserObjectType, bool Const>
class TRequestManager<TStreamingRequestHandler<ServiceType, RequestType, ResponseType, UserObjectType, Const>> :
	public TRequestManagerBase<TStreamingRequestHandler<ServiceType, RequestType, ResponseType, UserObjectType, Const>>
{
	using TRequestManagerBase<TStreamingRequestHandler<ServiceType, RequestType, ResponseType, UserObjectType, Const>>::TRequestManagerBase;
	using Base = TRequestManagerBase<TStreamingRequestHandler<ServiceType, RequestType, ResponseType, UserObjectType, Const>>;

public:
	virtual bool HasUnflushedWork() const override
	{
		// Either a write/finish is in flight, or we have responses waiting behind the
		// in-flight write (in the reliable queue or the conflation slot).
		return Base::State == FRequestManager::EState::RESPONDING
			|| Base::State == FRequestManager::EState::FINISHING
			|| !ResponseQueue.IsEmpty()
			|| PendingResponse.IsSet();
	}

	virtual void HandleAndRespond() override
	{
		check(Base::State == FRequestManager::EState::REQUESTED || Base::State == FRequestManager::EState::RESPONDING);

		if (!Base::ResponseDelegate.IsBound())
		{
			// First invocation for this request. Bind the delegate and run the user handler.
			// The delegate writes immediately if no write is in flight; otherwise it enqueues
			// for the next write-completion event to drain.
			Base::ResponseDelegate = TResponseDelegate<ResponseType>::CreateSPLambda(static_cast<FRequestManager*>(this), [this](const ResponseType& Response, grpc::Status Result)
			{
				if (Base::State == FRequestManager::EState::HANDLING)
				{
					Respond(Response, Result);
				}
				else
				{
					EnqueuePending(Response, Result);
				}
			});
			Base::State = FRequestManager::EState::HANDLING;
			Base::Handler->HandleRequest(Base::Request, Base::ResponseDelegate);
			return;
		}

		// A write just completed. Deliver whatever is waiting — the conflation slot holds at
		// most the newest response, the reliable queue holds an ordered backlog — otherwise
		// ask the user handler for more. An overflowed reliable stream finishes (loudly)
		// only after its queued responses have all been delivered.
		TPair<ResponseType, grpc::Status> ResponseItem;
		if (PendingResponse.IsSet())
		{
			ResponseItem = MoveTemp(PendingResponse.GetValue());
			PendingResponse.Reset();
			Respond(ResponseItem.Key, ResponseItem.Value);
		}
		else if (ResponseQueue.Dequeue(ResponseItem))
		{
			--QueuedResponses;
			Respond(ResponseItem.Key, ResponseItem.Value);
		}
		else if (bReliableOverflowed)
		{
			Base::State = FRequestManager::EState::FINISHING;
			Base::Responder.Finish(
				grpc::Status(
					grpc::RESOURCE_EXHAUSTED,
					"Client read too slowly for a reliable stream; delivered backlog then disconnected."),
				&(Base::Tag));
		}
		else
		{
			Base::State = FRequestManager::EState::HANDLING;
			Base::Handler->HandleRequest(Base::Request, Base::ResponseDelegate);
		}
	}

	virtual FRequestManager* Duplicate(int32 NewTag) const override
	{
		return new TRequestManager(NewTag, Base::ServiceName, Base::Service, Base::Handler);
	}

	virtual double GetRespondingSince() const override
	{
		return Base::State == FRequestManager::EState::RESPONDING ? RespondingSince : 0.0;
	}

	void Respond(const ResponseType& Response, grpc::Status Result)
	{
		if (!Result.ok())
		{
			// Consider non-OK result to mean there are no more responses available.
			Base::State = FRequestManager::EState::FINISHING;
			Base::Responder.Finish(Result, &(Base::Tag));
			return;
		}
		Base::State = FRequestManager::EState::RESPONDING;
		RespondingSince = FPlatformTime::Seconds();
		Base::Responder.Write(Response, &(Base::Tag));
	}

	/** Wall-clock seconds when the current write began; see FRequestManager::GetRespondingSince. */
	double RespondingSince = 0.0;

	/**
	 * Accepts a response produced while a write is already in flight, applying the handler's
	 * delivery policy so the backlog stays bounded. Runs on the same thread as the
	 * completion-queue pump (handlers respond from the game thread and FTempoServer ticks on
	 * the game thread), so slot and counter updates need no synchronization — the same
	 * assumption the pre-policy queue relied on.
	 */
	void EnqueuePending(const ResponseType& Response, grpc::Status Result)
	{
		if (Base::Handler->GetDeliveryPolicy() == EStreamDeliveryPolicy::ConflateKeepLatest)
		{
			if (PendingResponse.IsSet())
			{
				++DroppedResponses;
				const double Now = FPlatformTime::Seconds();
				// One line per throttle window, not per drop: a lagging image consumer drops
				// tens of responses per second, and the count carries the magnitude.
				if (Now - LastDropLogSeconds > 5.0)
				{
					UE_LOG(LogTempoCore, Warning,
						TEXT("%s stream client is reading slower than the server produces; "
							 "%llu stale responses dropped so far (newest kept)."),
						*Base::ServiceName.ToString(), DroppedResponses);
					LastDropLogSeconds = Now;
				}
			}
			PendingResponse.Emplace(Response, Result);
			return;
		}

		if (bReliableOverflowed)
		{
			// The stream is already condemned; the backlog drains and then finishes.
			return;
		}
		if (QueuedResponses >= MaxReliableQueuedResponses)
		{
			bReliableOverflowed = true;
			UE_LOG(LogTempoCore, Error,
				TEXT("%s reliable stream exceeded %d queued responses; the stream will be "
					 "ended with RESOURCE_EXHAUSTED after the backlog drains. The client "
					 "must read faster or reconnect."),
				*Base::ServiceName.ToString(), MaxReliableQueuedResponses);
			return;
		}
		ResponseQueue.Enqueue(TPair<ResponseType, grpc::Status>(Response, Result));
		++QueuedResponses;
	}

	/** Cap on the reliable backlog. Sized for chunked payloads (encoded video, events — tens
	 *  of KB each, so a few MB worst case); full-frame payloads belong on ConflateKeepLatest,
	 *  where the bound is a single response. */
	static constexpr int32 MaxReliableQueuedResponses = 256;

	/** Ordered backlog for ReliableCapped streams; depth tracked in QueuedResponses because
	 *  TQueue cannot count. Unused under ConflateKeepLatest. */
	TQueue<TPair<ResponseType, grpc::Status>> ResponseQueue;

	/** Newest undelivered response for ConflateKeepLatest streams; replacing it is the drop.
	 *  Unused under ReliableCapped. */
	TOptional<TPair<ResponseType, grpc::Status>> PendingResponse;

	/** Number of responses currently in ResponseQueue. */
	int32 QueuedResponses = 0;

	/** Set once a ReliableCapped stream overflows: no further responses are accepted, and the
	 *  stream finishes with RESOURCE_EXHAUSTED after the queue drains. */
	bool bReliableOverflowed = false;

	/** Total responses dropped by conflation over the stream's life, for the throttled log. */
	uint64 DroppedResponses = 0;

	/** Wall-clock seconds of the last drop log, so sustained lag logs once per window. */
	double LastDropLogSeconds = 0.0;
};

/**
 * Hosts a gRPC server and supports registering arbitrary gRPC services and handlers.
 */
class TEMPOCORE_API FTempoServer : public FTickableGameObject
{
public:
	FTempoServer();
	virtual ~FTempoServer() override;

	static FTempoServer& Get();

	virtual void Tick(float DeltaTime) override;
	virtual TStatId GetStatId() const override;
	virtual bool IsTickableInEditor() const override { return true; }
	virtual bool IsTickableWhenPaused() const override { return true; }

	template <class ServiceType, class... HandlerTypes>
	void RegisterService(HandlerTypes... Handlers)
	{
		using AsyncServiceType = typename ServiceType::AsyncService;
		const FName ServiceName(UTF8_TO_TCHAR(ServiceType::service_full_name()));
		if (Services.Contains(ServiceName))
		{
			// Already registered - perhaps by calling Activate before Register
			return;
		}
		AsyncServiceType* Service = new AsyncServiceType();
		Services.Emplace(ServiceName, Service);
		RegisterHandlers<AsyncServiceType, HandlerTypes...>(ServiceName, Service, Handlers...);
	}

	template <class ServiceType>
	void ActivateService(UObject* Object)
	{
		const FName ServiceName(UTF8_TO_TCHAR(ServiceType::service_full_name()));
		ActivateService(ServiceName, Object);
	}

	template <class ServiceType>
	void DeactivateService()
	{
		const FName ServiceName(UTF8_TO_TCHAR(ServiceType::service_full_name()));
		DeactivateService(ServiceName);
	}

protected:
	void Initialize();
	void Deinitialize();
	void Reinitialize();
	void TickInternal();

	void ActivateService(const FName& ServiceName, UObject* Object)
	{
		if (!Services.Contains(ServiceName) && Object->Implements<UTempoServiceProvider>() && !Server.IsValid())
		{
			// That service has not been registered, but we haven't started the server yet.
			// Maybe this object just tried to activate very early in engine initialization, and we can register it early?
			Cast<ITempoServiceProvider>(Object)->RegisterServices(*this);
		}
		for (const auto& RequestManager : RequestManagers)
		{
			if (RequestManager.Value->GetServiceName() == ServiceName)
			{
				RequestManager.Value->Activate(Object);
			}
		}
	}

	void DeactivateService(const FName& ServiceName)
	{
		for (const auto& RequestManager : RequestManagers)
		{
			if (RequestManager.Value->GetServiceName() == ServiceName)
			{
				RequestManager.Value->Deactivate();
			}
		}
	}

	// Credit: https://stackoverflow.com/a/44065093
	template <class...>
	struct False : std::bool_constant<false> { };

	// Zero-Handler case.
	template <class AsyncServiceType>
	static void RegisterHandlers(AsyncServiceType* Service)
	{
		static_assert(False<AsyncServiceType>{}, "RegisterHandlers must be called with at least one handler");
	}

	// One-Handler case.
	template <class AsyncServiceType, class HandlerType>
	void RegisterHandlers(const FName& ServiceName, AsyncServiceType* Service, HandlerType& Handler)
	{
		const int32 Tag = TagAllocator++;
		Handler.Init(Service);
		RequestManagers.Emplace(Tag, new TRequestManager<HandlerType>(Tag, ServiceName, Service, MakeShared<HandlerType>(MoveTemp(Handler))));
	}

	// Recursively register the handlers.
	template <class AsyncServiceType, class FirstHandlerType, class... RemainingHandlerTypes>
	void RegisterHandlers(const FName& ServiceName, AsyncServiceType* Service, FirstHandlerType& FirstHandler, RemainingHandlerTypes&... RemainingHandlers)
	{
		RegisterHandlers<AsyncServiceType, FirstHandlerType>(ServiceName, Service, FirstHandler);
		RegisterHandlers<AsyncServiceType, RemainingHandlerTypes...>(ServiceName, Service, RemainingHandlers...);
	}

	void HandleEventForTag(int32 Tag, bool bOk);

	bool bIsInitialized = false;

	int32 TagAllocator = 0;
	TMap<int32, TSharedPtr<FRequestManager>> RequestManagers;

	/** Wall-clock seconds of the last stale-stream sweep; the sweep runs every few seconds
	 *  from the tick rather than every tick. */
	double LastStaleSweepSeconds = 0.0;
	TMap<FName, TUniquePtr<grpc::Service>> Services;

	TUniquePtr<grpc::Server> Server;
	TUniquePtr<grpc::ServerCompletionQueue> CompletionQueue;

	FDelegateHandle OnPostEngineInitHandle;
	FDelegateHandle OnPostWorldInitializationHandle;
	FDelegateHandle OnWorldBeginPlayHandle;
	FDelegateHandle OnPreWorldFinishDestroyHandle;
	FDelegateHandle OnMovieSceneSequenceTickHandle;
};
