# message_center

<p align='right'>neozng1@hnu.edu.cn</p>

> TODO:
>
> 支持自定义队列长度，使得订阅者可以自行确定需要的队列长度，适应不同的需求

## 总览和封装说明

**重要定义：**

- 发布者：发布消息的对象。发布者会将自己的消息推送给所有订阅了某个特定**话题**的订阅者。
- 订阅者：获取消息的对象。订阅者在订阅了某个话题之后，可以通过接口获得该话题的消息。
- 话题（topic）：用于区分消息来源的对象。可以将一个话题看作一刊杂志，不同的发布者会将文章汇集到杂志上，而订阅者选择订阅一种杂志，然后就可以获取所有写在杂志上的文章。

`message_center` 是可选的发布订阅模块，适合多个订阅者分别获取同一份最新状态。由机器人层直接传递数据的组件无需注册话题。参见 [应用层通信机制](../../UserApp/APP层应用编写指引.md)。

需要被共享的消息，将会被**发布者**（publisher）发送到消息中心；要获取消息，则由**订阅者**（subscriber）从消息中心根据订阅的话题获取。在这之前，发布者要在消息中心完成**注册**，将自己要发布的消息类型和话题名称提交到消息中心；订阅者同样要先在消息中心完成订阅，将自己要接收的消息类型和话题名称提交到订阅中心。消息中心会根据**话题名称**，把订阅者绑定到发布相同名称的发布者上。

> 为了节省空间，数据结构上采用了链表+循环数组模拟队列的方式。C没有哈希表，因此让发布者保存所有订阅者的地址（实际上只保存首地址，然后通过链表访问所有订阅者）。

选用发布订阅的应用包含 `message_center.h`，在初始化时注册相应话题。以下四个接口用于注册和收发。

## 代码结构

.h 文件中包含了外部接口和类型定义，.c中包含了各个接口的具体实现。

## 外部接口

**在代码实现上，话题名实际上就是通过一个字符串体现的。**

```c
Subscriber_t* SubRegister(char* name,uint8_t data_len);

Publisher_t* PubRegister(char* name,uint8_t data_len);

uint8_t SubGetMessage(Subscriber_t* sub,void* data_ptr);

uint8_t PubPushMessage(Publisher_t* pub,void* data_ptr);
```

### 订阅者

订阅者应该保存一个订阅者类型的指针`Subscriber_t*`，在初始化的时候调用`SubRegister()`并传入要订阅的话题名和该话题对应消息的长度，可以直接输入字符串，示例如下，将从event_name订阅float数据：

```c
Subscriber_t* my_sub;
my_sub=SubRegister("event_name",sizeof(float));
```

订阅完毕后，在应用中通过`SubGetMessage()`获取消息，调用时传入订阅时获得的指针，以及要存放数据的指针。在使用的时候，建议使用强制类型转换将`data_ptr` cast成void*类型（好习惯）。

如果消息队列中有消息，返回值为1；否则，返回值为0，说明没有新的消息可用。

### 发布者

发布者应该保存一个发布者类型的指针，在初始化的时候传入要发布的话题名和该话题对应的消息长度。

完成注册后，通过`PubPushMessage()`发布新的消息。所有订阅了该话题的订阅者都会收到新的消息推送。

### 可修改的宏

```c
#define MAX_TOPIC_NAME_LEN  32  //最大的话题名长度,每个话题都由字符串来命名
#define QUEUE_SIZE 1            //消息队列的长度
```

`CheckName()` 要求话题名的字节数严格小于 `MAX_TOPIC_NAME_LEN`，当前最多 31 字节。`QUEUE_SIZE` 为 1 时，新消息覆盖未读旧值。需要逐条处理的事件不能依赖这一队列。

## 私有函数和定义

```c
static Publisher_t message_center = {
    .topic_name = "Message_Manager",
    .first_subs = NULL,
    .next_topic_node = NULL};

static void CheckName(char* name)
{
    if(strnlen(name,MAX_TOPIC_NAME_LEN+1)>=MAX_TOPIC_NAME_LEN)
    {
        while (1); // 进入这里说明话题名超出长度限制
    }
}
```

`message_center`内部保存了指向第一个发布者的指针，可以看作整个消息中心的抽象。通过这个变量，可以访问所有发布者和订阅者。它将会在各个函数中作为dumb_head（哑结点）以简化逻辑，这样不需要对链表头进行特殊处理。

`CheckName()`在发布者/订阅者注册的时候被调用，用于检查话题名是否超过长度限制。超长后会进入死循环，方便开发者检查。

## 注册、发布与读取

在 [message_center.c](message_center.c) 中，每个话题对应一个发布者节点，每次订阅都会创建独立的订阅者和队列。

```mermaid
flowchart LR
    P["PubRegister"] --> T["按话题名查找或创建节点"]
    S["SubRegister"] --> T
    T -->|订阅时追加| Q["独立的订阅者队列"]
    W["PubPushMessage"] -->|遍历该话题的订阅者| Q
    Q --> R["SubGetMessage"]
```

- 发布者和订阅者可以按任意先后顺序注册。对已有话题调用 `PubRegister` 会返回同一节点。一个应用要订阅多个话题，就为每个话题调用一次 `SubRegister`。
- 同一话题使用相同的消息类型。注册时的 `sizeof(your_data)` 必须能用 `uint8_t` 表示。实现会检查长度是否一致，字段布局由调用方保证。
- 每次发布都会把消息复制到各订阅者自己的队列。队列已满时先丢弃最早的未读消息。一个订阅者读取数据不会影响其他订阅者。
- 例如连续发布 A、B 后再读取，在当前深度为 1 的队列中，第一次读取返回 1 并得到 B。若无新发布，第二次读取返回 0，目标缓冲区仍保留旧值。

## 示例代码

```c
typedef struct 
{
    float a;
    uint8_t b;
    uint32_t c;
}good;

good g1;
good g2;
good pub_data={.a=1,.b=2,.c=3};
// 一个发布者,两个订阅者
Subscriber_t* s=SubRegister("test",sizeof(good));
Subscriber_t* ss=SubRegister("test",sizeof(good));
Publisher_t* p=PubRegister("test",sizeof(good));
// 推送消息
PubPushMessage(p,&pub_data);
pub_data.a=4;
pub_data.b=5;
pub_data.c=6;
// 推送新消息
PubPushMessage(p,&pub_data);
volatile uint8_t d= 0; // 确定收到的消息是否有效,可以根据d的值进一步处理
d=SubGetMessage(s,&g1);
d=SubGetMessage(s,&g1);
d=SubGetMessage(s,&g1); // 此时d等于0
d=SubGetMessage(ss,&g2);
```
