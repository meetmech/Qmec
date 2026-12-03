#pragma once
#include <atomic>
#include <cstddef>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <queue>
#include <thread>
#include <vector>

namespace qmec::core
{
	class JobSystem
	{
	public:

		explicit JobSystem(std::size_t workerCount);
		~JobSystem();

		JobSystem(const JobSystem&) = delete;
		JobSystem operator=(const JobSystem&) = delete;

		void Submit(std::function<void()> job);

		void WaitIdle();
		void Shutdown();

		std::size_t GetWorkerCount() const noexcept;

private:
	using Job = std::function<void()>;

	void WorkerLoop();

	std::vector<std::thread> workers_;
	std::queue<Job> jobQueue_;
	std::mutex queueMutex_;
	std::condition_variable condition_;
	std::atomic<std::size_t> outstandingJobs_{ 0 };
	std::mutex idleMutex_;
	std::condition_variable idleCondition_;
	bool stopping_ = false;
	};
}
